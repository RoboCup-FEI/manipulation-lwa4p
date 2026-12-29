#include "manipulation_skill_server/gripper_command_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/parameters.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_action/create_client.hpp"

namespace manipulation_skill_server
{

namespace
{

using GripperCommand = control_msgs::action::GripperCommand;
using Clock = std::chrono::steady_clock;

// A negative effort is a plain move for every gripper.
constexpr double PLAIN_MOVE = -1.0;

Clock::duration to_clock(std::chrono::duration<double> duration)
{
  return std::chrono::duration_cast<Clock::duration>(duration);
}

// The outcome of a goal that did not succeed.
Outcome failure_outcome(const WaitedGoal<GripperCommand> & waited)
{
  // Only the gripper's own CANCELED confirms that the fingers stopped on request.
  const bool stopped =
    waited.stop_requested && waited.result.code == rclcpp_action::ResultCode::CANCELED;
  if (stopped && !waited.timed_out) {
    return make_outcome(Outcome::CANCELED, "fingers stopped");
  }
  if (stopped) {
    return make_outcome(
      Outcome::EXECUTION_FAILED, "the fingers did not finish in time; stopped them");
  }
  return make_outcome(Outcome::EXECUTION_FAILED, "the gripper aborted the command");
}

}  // namespace

GripperCommandBackend::GripperCommandBackend(
  rclcpp::Node::SharedPtr node, GripperCommandTiming timing)
: node_(std::move(node)),
  joint_name_(required_parameter<std::string>(*node_, "gripper_command.joint_name")),
  timing_(timing)
{
  const std::string action =
    parameter<std::string>(*node_, "gripper_command.action", "gripper_controller/gripper_cmd");
  if (joint_name_.empty() || action.empty()) {
    throw std::invalid_argument(
      "gripper_command.joint_name and gripper_command.action must not be empty");
  }
  server_name_ = "the gripper action " + action;
  client_ = rclcpp_action::create_client<GripperCommand>(node_, action);
  joint_states_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::QoS(10),
    [this](const sensor_msgs::msg::JointState & message) {on_joint_state(message);});
}

std::optional<double> GripperCommandBackend::gap_m()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (
    !latest_sample_ || Clock::now() - latest_sample_->received > to_clock(timing_.state_timeout))
  {
    return std::nullopt;
  }
  return latest_sample_->gap_m;
}

std::optional<double> GripperCommandBackend::next_gap_m()
{
  const auto now = Clock::now();
  std::optional<double> gap;
  wait_until(
    [this, now, &gap]() {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (latest_sample_ && latest_sample_->received > now) {
        gap = latest_sample_->gap_m;
      }
      return gap.has_value();
    },
    now + to_clock(timing_.state_timeout), []() {return false;});
  return gap;
}

void GripperCommandBackend::on_joint_state(const sensor_msgs::msg::JointState & message)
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

std::optional<WaitedGoal<GripperCommand>> GripperCommandBackend::command(
  double position_m, double max_effort_n, const CancelCheck & canceled, Outcome & failure)
{
  GripperCommand::Goal goal;
  goal.command.position = position_m;
  goal.command.max_effort = max_effort_n;
  const auto handle =
    send_goal(*client_, goal, to_clock(timing_.answer_timeout), canceled, server_name_, failure);
  if (!handle) {
    return std::nullopt;
  }
  return wait_for_goal(
    *client_, handle, node_->get_node_base_interface()->get_context(),
    Clock::now() + to_clock(timing_.motion_timeout), to_clock(timing_.stop_timeout), canceled,
    server_name_);
}

Outcome GripperCommandBackend::close(
  double object_width_m, double force_n, const CancelCheck & canceled)
{
  Outcome failure;
  const auto waited = command(object_width_m, force_n, canceled, failure);
  if (!waited) {
    return failure;
  }
  if (waited->result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    const std::string gap = gap_text(waited->result.result->position);
    if (waited->result.result->stalled) {
      return make_outcome(
        Outcome::SUCCESS, "holding at " + gap + ", expected " + gap_text(object_width_m));
    }
    // Mock hardware, or fingers that were not open wider than the object: a plain move.
    return make_outcome(
      Outcome::GRIP_FAILED, "the fingers moved to " + gap + " and the gripper reports no object");
  }
  if (waited->result.code == rclcpp_action::ResultCode::ABORTED && !waited->stop_requested) {
    const std::optional<double> gap = next_gap_m();
    if (gap && *gap < object_width_m) {
      return make_outcome(
        Outcome::GRIP_FAILED, "closed to " + gap_text(*gap) + " without an object");
    }
  }
  return failure_outcome(*waited);
}

Outcome GripperCommandBackend::open_to(double target_gap_m, const CancelCheck & canceled)
{
  Outcome failure;
  const auto waited = command(target_gap_m, PLAIN_MOVE, canceled, failure);
  if (!waited) {
    return failure;
  }
  if (waited->result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return make_outcome(Outcome::SUCCESS, "opened to " + gap_text(target_gap_m));
  }
  return failure_outcome(*waited);
}

}  // namespace manipulation_skill_server
