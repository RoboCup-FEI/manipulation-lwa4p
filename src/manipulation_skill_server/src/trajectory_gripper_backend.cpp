#include "manipulation_skill_server/trajectory_gripper_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "manipulation_skill_server/action_waiting.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/parameters.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_action/create_client.hpp"

namespace manipulation_skill_server
{

namespace
{

using Clock = std::chrono::steady_clock;

// Even a tiny gap change gets a short ramp instead of a step command.
constexpr std::chrono::duration<double> MIN_TRAVEL_TIME{0.1};

Clock::duration to_clock(std::chrono::duration<double> duration)
{
  return std::chrono::duration_cast<Clock::duration>(duration);
}

std::string non_empty_parameter(
  rclcpp::Node & node, const std::string & name, const std::string & default_value)
{
  std::string value = parameter<std::string>(node, name, default_value);
  if (value.empty()) {
    throw std::invalid_argument(name + " must not be empty");
  }
  return value;
}

double positive_parameter(rclcpp::Node & node, const std::string & name, double default_value)
{
  const double value = parameter<double>(node, name, default_value);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(name + " must be positive and finite");
  }
  return value;
}

std::string result_text(const control_msgs::action::FollowJointTrajectory::Result::SharedPtr & r)
{
  if (!r) {
    return "no result";
  }
  return "error " + std::to_string(r->error_code) +
         (r->error_string.empty() ? "" : " (" + r->error_string + ")");
}

}  // namespace

TrajectoryGripperBackend::TrajectoryGripperBackend(
  rclcpp::Node::SharedPtr node, TrajectoryGripperTiming timing)
: node_(std::move(node)),
  joint_name_(required_parameter<std::string>(*node_, "trajectory_gripper.joint_name")),
  speed_mps_(positive_parameter(*node_, "trajectory_gripper.speed_mps", 0.05)),
  empty_gap_m_(positive_parameter(*node_, "trajectory_gripper.empty_gap_m", 0.003)),
  timing_(timing)
{
  if (joint_name_.empty()) {
    throw std::invalid_argument("trajectory_gripper.joint_name must not be empty");
  }
  const std::string action = non_empty_parameter(
    *node_, "trajectory_gripper.action", "gripper_controller/follow_joint_trajectory");
  server_name_ = "the gripper action " + action;
  client_ = rclcpp_action::create_client<FollowJointTrajectory>(node_, action);
  joint_states_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState & message) {on_joint_state(message);});
}

std::optional<double> TrajectoryGripperBackend::gap_m()
{
  const std::optional<GapSample> sample = fresh_sample();
  if (!sample) {
    return std::nullopt;
  }
  return sample->gap_m;
}

std::optional<TrajectoryGripperBackend::GapSample> TrajectoryGripperBackend::fresh_sample()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (
    !latest_sample_ || Clock::now() - latest_sample_->received > to_clock(timing_.state_timeout))
  {
    return std::nullopt;
  }
  return latest_sample_;
}

void TrajectoryGripperBackend::on_joint_state(const sensor_msgs::msg::JointState & message)
{
  const auto joint = std::find(message.name.begin(), message.name.end(), joint_name_);
  if (joint == message.name.end()) {
    return;
  }
  const auto index = static_cast<std::size_t>(joint - message.name.begin());
  if (index >= message.position.size()) {
    return;
  }
  const double gap = message.position[index];
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!std::isfinite(gap)) {
    latest_sample_.reset();
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000, "the gap of %s is not finite",
      joint_name_.c_str());
    return;
  }
  latest_sample_ = GapSample{gap, Clock::now()};
}

Outcome TrajectoryGripperBackend::close(
  double object_width_m, double force_n, const CancelCheck & canceled)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return make_outcome(Outcome::EXECUTION_FAILED, "no current gap of " + joint_name_);
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "grip: this gripper sets no force; %.0f N is not applied, the finger drive decides", force_n);

  const auto closing_time = travel_time(*start_gap, 0.0);
  Outcome failure;
  const auto handle = send_goal(
    *client_, make_goal({{0.0, closing_time}, {0.0, closing_time + timing_.hold}}),
    to_clock(timing_.answer_timeout), canceled, server_name_, failure);
  if (!handle) {
    return failure;
  }
  return wait_until_fingers_stop(handle, object_width_m, closing_time, canceled);
}

Outcome TrajectoryGripperBackend::wait_until_fingers_stop(
  const GoalHandle::SharedPtr & handle, double object_width_m,
  std::chrono::duration<double> closing_time, const CancelCheck & canceled)
{
  auto result_future = client_->async_get_result(handle);
  const auto context = node_->get_node_base_interface()->get_context();
  const auto sent_time = Clock::now();
  const auto deadline = sent_time + to_clock(closing_time + timing_.timeout_margin);
  // The fingers count as stopped once the gaps that arrived during the stall time after this
  // one stay within the stall distance of it. Gaps from before the command or repeated reads of one
  // old gap prove nothing.
  std::optional<GapSample> anchor;
  while (result_future.wait_for(POLL_PERIOD) != std::future_status::ready) {
    if (!rclcpp::ok(context)) {
      throw std::runtime_error("ROS shut down during a grip; the fingers may still move");
    }
    if (canceled()) {
      return stop_closing(handle, result_future, Outcome::CANCELED, "fingers stopped");
    }
    const std::optional<GapSample> sample = fresh_sample();
    if (!sample) {
      return stop_closing(
        handle, result_future, Outcome::EXECUTION_FAILED, "lost the gap of " + joint_name_);
    }
    const double gap = sample->gap_m;
    if (Clock::now() > deadline) {
      return stop_closing(
        handle, result_future, Outcome::EXECUTION_FAILED,
        "the fingers did not stop in time; stopped them at " + gap_text(gap));
    }
    if (sample->received < sent_time) {
      continue;
    }
    if (!anchor || std::abs(gap - anchor->gap_m) > timing_.stall_distance_m) {
      anchor = sample;
    } else if (sample->received - anchor->received >= to_clock(timing_.stall_time)) {
      // The goal stays active: the fingers keep pressing until the next gripper command.
      if (gap > empty_gap_m_) {
        return make_outcome(
          Outcome::SUCCESS,
          "holding at " + gap_text(gap) + ", expected " + gap_text(object_width_m));
      }
      return make_outcome(
        Outcome::GRIP_FAILED, "closed to " + gap_text(gap) + " without an object");
    }
  }
  return make_outcome(
    Outcome::EXECUTION_FAILED,
    "the gripper controller ended the grip: " + result_text(result_future.get().result));
}

Outcome TrajectoryGripperBackend::stop_closing(
  const GoalHandle::SharedPtr & handle,
  std::shared_future<GoalHandle::WrappedResult> & result_future, std::uint8_t code,
  const std::string & message)
{
  cancel_and_wait(
    *client_, handle, result_future, node_->get_node_base_interface()->get_context(),
    to_clock(timing_.answer_timeout), server_name_);
  return make_outcome(code, message);
}

Outcome TrajectoryGripperBackend::open_to(double target_gap_m, const CancelCheck & canceled)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return make_outcome(Outcome::EXECUTION_FAILED, "no current gap of " + joint_name_);
  }
  const auto opening_time = travel_time(*start_gap, target_gap_m);
  Outcome failure;
  const auto handle = send_goal(
    *client_, make_goal({{target_gap_m, opening_time}}), to_clock(timing_.answer_timeout), canceled,
    server_name_, failure);
  if (!handle) {
    return failure;
  }

  const WaitedGoal<FollowJointTrajectory> waited = wait_for_goal(
    *client_, handle, node_->get_node_base_interface()->get_context(),
    Clock::now() + to_clock(opening_time + timing_.timeout_margin),
    to_clock(timing_.answer_timeout), canceled, server_name_);
  if (waited.result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return make_outcome(Outcome::SUCCESS, "opened to " + gap_text(target_gap_m));
  }
  if (waited.timed_out) {
    return make_outcome(
      Outcome::EXECUTION_FAILED, "the fingers did not open in time; stopped them");
  }
  if (waited.stop_requested) {
    return make_outcome(Outcome::CANCELED, "fingers stopped");
  }
  return make_outcome(
    Outcome::EXECUTION_FAILED,
    "the gripper controller aborted the motion: " + result_text(waited.result.result));
}

TrajectoryGripperBackend::FollowJointTrajectory::Goal TrajectoryGripperBackend::make_goal(
  const std::vector<GapPoint> & points) const
{
  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = {joint_name_};
  for (const GapPoint & point : points) {
    trajectory_msgs::msg::JointTrajectoryPoint message;
    message.positions = {point.gap_m};
    message.time_from_start =
      rclcpp::Duration(std::chrono::duration_cast<std::chrono::nanoseconds>(point.time));
    goal.trajectory.points.push_back(message);
  }
  return goal;
}

std::chrono::duration<double> TrajectoryGripperBackend::travel_time(
  double from_m, double to_m) const
{
  return std::max(
    MIN_TRAVEL_TIME, std::chrono::duration<double>(std::abs(to_m - from_m) / speed_mps_));
}

}  // namespace manipulation_skill_server
