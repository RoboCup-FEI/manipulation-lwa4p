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

bool positive_finite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

void validate(const TrajectoryGripperOptions & options)
{
  if (options.joint_name.empty() || options.action.empty() || options.joint_states_topic.empty()) {
    throw std::invalid_argument("the gripper joint, action and joint_states topic must be set");
  }
  const bool all_positive = positive_finite(options.speed_mps) &&
    positive_finite(options.empty_gap_m) && positive_finite(options.stall_time.count()) &&
    positive_finite(options.stall_distance_m) && positive_finite(options.hold.count()) &&
    positive_finite(options.answer_timeout.count()) &&
    positive_finite(options.timeout_margin.count()) &&
    positive_finite(options.state_timeout.count());
  if (!all_positive) {
    throw std::invalid_argument("the trajectory gripper settings must be positive and finite");
  }
}

std::string result_text(const control_msgs::action::FollowJointTrajectory::Result::SharedPtr & r)
{
  if (!r) {
    return "no result";
  }
  return "error " + std::to_string(r->error_code) +
         (r->error_string.empty() ? "" : " (" + r->error_string + ")");
}

std::chrono::duration<double> seconds_parameter(
  rclcpp::Node & node, const std::string & name, std::chrono::duration<double> default_value)
{
  return std::chrono::duration<double>(parameter<double>(node, name, default_value.count()));
}

}  // namespace

TrajectoryGripperOptions load_trajectory_gripper_options(rclcpp::Node & node)
{
  const std::string prefix = "gripper.trajectory.";
  const TrajectoryGripperOptions defaults;
  TrajectoryGripperOptions options;
  options.joint_name = required_parameter<std::string>(node, prefix + "joint_name");
  options.action = parameter<std::string>(node, prefix + "action", defaults.action);
  options.joint_states_topic =
    parameter<std::string>(node, prefix + "joint_states_topic", defaults.joint_states_topic);
  options.speed_mps = parameter<double>(node, prefix + "speed_mps", defaults.speed_mps);
  options.empty_gap_m = parameter<double>(node, prefix + "empty_gap_m", defaults.empty_gap_m);
  options.stall_time = seconds_parameter(node, prefix + "stall_time_s", defaults.stall_time);
  options.stall_distance_m =
    parameter<double>(node, prefix + "stall_distance_m", defaults.stall_distance_m);
  options.hold = seconds_parameter(node, prefix + "hold_s", defaults.hold);
  options.answer_timeout =
    seconds_parameter(node, prefix + "answer_timeout_s", defaults.answer_timeout);
  options.timeout_margin =
    seconds_parameter(node, prefix + "timeout_margin_s", defaults.timeout_margin);
  options.state_timeout =
    seconds_parameter(node, prefix + "state_timeout_s", defaults.state_timeout);
  return options;
}

TrajectoryGripperBackend::TrajectoryGripperBackend(
  rclcpp::Node::SharedPtr node, TrajectoryGripperOptions options)
: node_(std::move(node)), options_(std::move(options))
{
  validate(options_);
  client_ = rclcpp_action::create_client<FollowJointTrajectory>(node_, options_.action);
  joint_states_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    options_.joint_states_topic, rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState & message) {on_joint_state(message);});
}

std::optional<double> TrajectoryGripperBackend::gap_m()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!latest_gap_m_ || Clock::now() - latest_gap_time_ > to_clock(options_.state_timeout)) {
    return std::nullopt;
  }
  return latest_gap_m_;
}

void TrajectoryGripperBackend::on_joint_state(const sensor_msgs::msg::JointState & message)
{
  const auto joint = std::find(message.name.begin(), message.name.end(), options_.joint_name);
  if (joint == message.name.end()) {
    return;
  }
  const auto index = static_cast<std::size_t>(joint - message.name.begin());
  if (index >= message.position.size()) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  latest_gap_m_ = message.position[index];
  latest_gap_time_ = Clock::now();
}

GripExecution TrajectoryGripperBackend::close(
  double object_width_m, double force_n, const CancellationToken & cancellation)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return {GripStatus::Failed, "no current gap of " + options_.joint_name};
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "grip: this gripper sets no force; %.0f N is not applied, the finger drive decides", force_n);

  const auto closing = travel_time(*start_gap, 0.0);
  const SentGoal<FollowJointTrajectory> sent = send_goal(
    *client_, make_goal({{0.0, closing}, {0.0, closing + options_.hold}}),
    to_clock(options_.answer_timeout), cancellation, SERVER_NAME);
  switch (sent.status) {
    case SendStatus::Sent:
      break;
    case SendStatus::Canceled:
      return {GripStatus::Canceled, "canceled before the fingers moved"};
    case SendStatus::NoServer:
      return {GripStatus::Failed, "no gripper action " + options_.action};
    case SendStatus::Rejected:
      return {GripStatus::Failed, "the gripper controller rejected the grip"};
  }

  auto result_future = client_->async_get_result(sent.handle);
  const auto context = node_->get_node_base_interface()->get_context();
  const auto deadline = Clock::now() + to_clock(closing + options_.timeout_margin);
  double anchor_gap = *start_gap;
  auto anchor_time = Clock::now();
  while (result_future.wait_for(POLL_PERIOD) != std::future_status::ready) {
    if (!rclcpp::ok(context)) {
      throw std::runtime_error("ROS shut down during a grip; the fingers may still move");
    }
    if (cancellation.cancel_requested()) {
      return stop_grip(sent.handle, result_future, GripStatus::Canceled, "fingers stopped");
    }
    const std::optional<double> gap = gap_m();
    if (!gap) {
      return stop_grip(
        sent.handle, result_future, GripStatus::Failed, "lost the gap of " + options_.joint_name);
    }
    if (Clock::now() > deadline) {
      return stop_grip(
        sent.handle, result_future, GripStatus::Failed,
        "the fingers did not stop in time; stopped them at " + gap_text(*gap));
    }
    if (std::abs(*gap - anchor_gap) > options_.stall_distance_m) {
      anchor_gap = *gap;
      anchor_time = Clock::now();
      continue;
    }
    if (Clock::now() - anchor_time >= to_clock(options_.stall_time)) {
      // The goal stays active: the fingers keep pressing until the next gripper command.
      if (*gap > options_.empty_gap_m) {
        return {
          GripStatus::Holding,
          "holding at " + gap_text(*gap) + ", expected " + gap_text(object_width_m)};
      }
      return {GripStatus::Empty, "closed to " + gap_text(*gap) + " without an object"};
    }
  }
  return {
    GripStatus::Failed,
    "the gripper controller ended the grip: " + result_text(result_future.get().result)};
}

GripExecution TrajectoryGripperBackend::stop_grip(
  const GoalHandle::SharedPtr & handle,
  std::shared_future<GoalHandle::WrappedResult> & result_future, GripStatus status,
  const std::string & message)
{
  cancel_and_wait(
    *client_, handle, result_future, node_->get_node_base_interface()->get_context(),
    to_clock(options_.answer_timeout), SERVER_NAME);
  return {status, message};
}

ExecutionResult TrajectoryGripperBackend::open_to(
  double target_gap_m, const CancellationToken & cancellation)
{
  const std::optional<double> start_gap = gap_m();
  if (!start_gap) {
    return {ExecutionStatus::Failed, "no current gap of " + options_.joint_name};
  }
  const auto opening = travel_time(*start_gap, target_gap_m);
  const SentGoal<FollowJointTrajectory> sent = send_goal(
    *client_, make_goal({{target_gap_m, opening}}), to_clock(options_.answer_timeout),
    cancellation, SERVER_NAME);
  switch (sent.status) {
    case SendStatus::Sent:
      break;
    case SendStatus::Canceled:
      return {ExecutionStatus::Canceled, "canceled before the fingers moved"};
    case SendStatus::NoServer:
      return {ExecutionStatus::Failed, "no gripper action " + options_.action};
    case SendStatus::Rejected:
      return {ExecutionStatus::Failed, "the gripper controller rejected the motion"};
  }

  const WaitedGoal<FollowJointTrajectory> waited = wait_for_goal(
    *client_, sent.handle, node_->get_node_base_interface()->get_context(),
    Clock::now() + to_clock(opening + options_.timeout_margin), to_clock(options_.answer_timeout),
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
  goal.trajectory.joint_names = {options_.joint_name};
  for (const GapPoint & point : points) {
    trajectory_msgs::msg::JointTrajectoryPoint message;
    message.positions = {point.gap_m};
    message.time_from_start = rclcpp::Duration(
      std::chrono::duration_cast<std::chrono::nanoseconds>(point.time));
    goal.trajectory.points.push_back(message);
  }
  return goal;
}

std::chrono::duration<double> TrajectoryGripperBackend::travel_time(
  double from_m, double to_m) const
{
  return std::max(
    MIN_TRAVEL_TIME, std::chrono::duration<double>(std::abs(to_m - from_m) / options_.speed_mps));
}

}  // namespace manipulation_skill_server
