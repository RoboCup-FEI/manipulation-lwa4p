#include "manipulation_skill_server/trajectory_gripper_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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
constexpr char SERVER_NAME[] = "the gripper controller";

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

std::chrono::duration<double> seconds_parameter(
  rclcpp::Node & node, const std::string & name, double default_s)
{
  return std::chrono::duration<double>(positive_parameter(node, name, default_s));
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

TrajectoryGripperBackend::TrajectoryGripperBackend(rclcpp::Node::SharedPtr node)
: node_(std::move(node)),
  joint_name_(required_parameter<std::string>(*node_, "trajectory_gripper.joint_name")),
  action_(non_empty_parameter(
      *node_, "trajectory_gripper.action", "gripper_controller/follow_joint_trajectory")),
  speed_mps_(positive_parameter(*node_, "trajectory_gripper.speed_mps", 0.05)),
  empty_gap_m_(positive_parameter(*node_, "trajectory_gripper.empty_gap_m", 0.003)),
  stall_time_(seconds_parameter(*node_, "trajectory_gripper.stall_time_s", 0.3)),
  stall_distance_m_(positive_parameter(*node_, "trajectory_gripper.stall_distance_m", 0.0005)),
  hold_(seconds_parameter(*node_, "trajectory_gripper.hold_s", 3600.0)),
  answer_timeout_(seconds_parameter(*node_, "trajectory_gripper.answer_timeout_s", 5.0)),
  timeout_margin_(seconds_parameter(*node_, "trajectory_gripper.timeout_margin_s", 5.0)),
  state_timeout_(seconds_parameter(*node_, "trajectory_gripper.state_timeout_s", 1.0))
{
  if (joint_name_.empty()) {
    throw std::invalid_argument("trajectory_gripper.joint_name must not be empty");
  }
  client_ = rclcpp_action::create_client<FollowJointTrajectory>(node_, action_);
  joint_states_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    non_empty_parameter(*node_, "trajectory_gripper.joint_states_topic", "joint_states"),
    rclcpp::QoS(10),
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
  if (!latest_sample_ || Clock::now() - latest_sample_->received > to_clock(state_timeout_)) {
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

ClosingResult TrajectoryGripperBackend::close(
  double object_width_m, double force_n, const CancellationToken & cancellation)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return {ClosingStatus::Failed, "no current gap of " + joint_name_};
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "grip: this gripper sets no force; %.0f N is not applied, the finger drive decides", force_n);

  const auto closing_time = travel_time(*start_gap, 0.0);
  const SentGoal<FollowJointTrajectory> sent = send_goal(
    *client_, make_goal({{0.0, closing_time}, {0.0, closing_time + hold_}}),
    to_clock(answer_timeout_), cancellation, SERVER_NAME);
  switch (sent.status) {
    case SendStatus::Sent:
      return wait_until_fingers_stop(sent.handle, object_width_m, closing_time, cancellation);
    case SendStatus::Canceled:
      return {ClosingStatus::Canceled, "canceled before the fingers moved"};
    case SendStatus::NoServer:
      return {ClosingStatus::Failed, "no gripper action " + action_};
    case SendStatus::Rejected:
      return {ClosingStatus::Failed, "the gripper controller rejected the grip"};
  }
  return {ClosingStatus::Failed, "unknown send status"};
}

ClosingResult TrajectoryGripperBackend::wait_until_fingers_stop(
  const GoalHandle::SharedPtr & handle, double object_width_m,
  std::chrono::duration<double> closing_time, const CancellationToken & cancellation)
{
  auto result_future = client_->async_get_result(handle);
  const auto context = node_->get_node_base_interface()->get_context();
  const auto sent_time = Clock::now();
  const auto deadline = sent_time + to_clock(closing_time + timeout_margin_);
  // The fingers count as stopped once the gaps that arrived during stall_time_ after this one
  // stay within stall_distance_m_ of it. Gaps from before the command or repeated reads of one
  // old gap prove nothing.
  std::optional<GapSample> anchor;
  while (result_future.wait_for(POLL_PERIOD) != std::future_status::ready) {
    if (!rclcpp::ok(context)) {
      throw std::runtime_error("ROS shut down during a grip; the fingers may still move");
    }
    if (cancellation.cancel_requested()) {
      return stop_closing(handle, result_future, ClosingStatus::Canceled, "fingers stopped");
    }
    const std::optional<GapSample> sample = fresh_sample();
    if (!sample) {
      return stop_closing(
        handle, result_future, ClosingStatus::Failed, "lost the gap of " + joint_name_);
    }
    const double gap = sample->gap_m;
    if (Clock::now() > deadline) {
      return stop_closing(
        handle, result_future, ClosingStatus::Failed,
        "the fingers did not stop in time; stopped them at " + gap_text(gap));
    }
    if (sample->received < sent_time) {
      continue;
    }
    if (!anchor || std::abs(gap - anchor->gap_m) > stall_distance_m_) {
      anchor = sample;
    } else if (sample->received - anchor->received >= to_clock(stall_time_)) {
      // The goal stays active: the fingers keep pressing until the next gripper command.
      if (gap > empty_gap_m_) {
        return {
          ClosingStatus::Holding,
          "holding at " + gap_text(gap) + ", expected " + gap_text(object_width_m)};
      }
      return {ClosingStatus::Empty, "closed to " + gap_text(gap) + " without an object"};
    }
  }
  return {
    ClosingStatus::Failed,
    "the gripper controller ended the grip: " + result_text(result_future.get().result)};
}

ClosingResult TrajectoryGripperBackend::stop_closing(
  const GoalHandle::SharedPtr & handle,
  std::shared_future<GoalHandle::WrappedResult> & result_future, ClosingStatus status,
  const std::string & message)
{
  cancel_and_wait(
    *client_, handle, result_future, node_->get_node_base_interface()->get_context(),
    to_clock(answer_timeout_), SERVER_NAME);
  return {status, message};
}

ExecutionResult TrajectoryGripperBackend::open_to(
  double target_gap_m, const CancellationToken & cancellation)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return {ExecutionStatus::Failed, "no current gap of " + joint_name_};
  }
  const auto opening_time = travel_time(*start_gap, target_gap_m);
  const SentGoal<FollowJointTrajectory> sent = send_goal(
    *client_, make_goal({{target_gap_m, opening_time}}), to_clock(answer_timeout_), cancellation,
    SERVER_NAME);
  switch (sent.status) {
    case SendStatus::Sent:
      break;
    case SendStatus::Canceled:
      return {ExecutionStatus::Canceled, "canceled before the fingers moved"};
    case SendStatus::NoServer:
      return {ExecutionStatus::Failed, "no gripper action " + action_};
    case SendStatus::Rejected:
      return {ExecutionStatus::Failed, "the gripper controller rejected the motion"};
  }

  const WaitedGoal<FollowJointTrajectory> waited = wait_for_goal(
    *client_, sent.handle, node_->get_node_base_interface()->get_context(),
    Clock::now() + to_clock(opening_time + timeout_margin_), to_clock(answer_timeout_),
    cancellation, SERVER_NAME);
  if (waited.result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return {ExecutionStatus::Succeeded, "opened to " + gap_text(target_gap_m)};
  }
  if (waited.timed_out) {
    return {ExecutionStatus::Failed, "the fingers did not open in time; stopped them"};
  }
  if (waited.stop_requested) {
    return {ExecutionStatus::Canceled, "fingers stopped"};
  }
  return {
    ExecutionStatus::Failed,
    "the gripper controller aborted the motion: " + result_text(waited.result.result)};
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
