#pragma once

#include <chrono>
#include <mutex>
#include <optional>
#include <string>

#include "control_msgs/action/gripper_command.hpp"
#include "manipulation_skill_server/action_waiting.hpp"
#include "manipulation_skill_server/gripper_backend.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_action/client.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace manipulation_skill_server
{

/// @brief The waits of `GripperCommandBackend`.
///
/// Not ROS parameters: an operator has no reason to change them, and the tests pass faster ones.
struct GripperCommandTiming
{
  /// For the action server to appear and for its answer to a goal.
  std::chrono::duration<double> answer_timeout{5.0};
  /// For a whole motion; then the backend stops the fingers.
  std::chrono::duration<double> motion_timeout{30.0};
  /// For the gripper to end a goal after a cancel request. Longer than the gripper adapter of
  /// Isaac Sim waits for its controller, so that its answer arrives.
  std::chrono::duration<double> stop_timeout{15.0};
  /// A gap older than this from `joint_states` counts as unknown.
  std::chrono::duration<double> state_timeout{1.0};
};

/// @brief A gripper that serves `control_msgs/action/GripperCommand`, as on every backend.
///
/// The gripper itself detects an object and keeps pressing it after the result, until its next
/// command. The gap comes from `joint_states`.
/// The node's executor must spin while the backend waits for the gripper: the client and the
/// subscription live on the node.
class GripperCommandBackend : public GripperBackend
{
public:
  /// @brief Creates the action client and subscribes to `joint_states`.
  ///
  /// Parameters: `gripper_command.joint_name` (required) and `.action` (default
  /// "gripper_controller/gripper_cmd"); see docs/manipulation_skill_server/parameters.md.
  /// @param node The node for the parameters, the action client, the subscription and logging.
  /// @param timing The waits.
  /// @throws std::invalid_argument if a parameter is missing or empty.
  explicit GripperCommandBackend(
    rclcpp::Node::SharedPtr node, GripperCommandTiming timing = GripperCommandTiming());

  std::optional<double> gap_m() override;

  /// @brief Sends the object width with the force, which makes the gripper grasp.
  ///
  /// `SUCCESS` needs `stalled` in the result. The gripper aborts both an empty grasp and a
  /// failure, so an aborted grasp is `GRIP_FAILED` only if the fingers closed past the object
  /// width, and `EXECUTION_FAILED` otherwise.
  /// @throws std::runtime_error if the gripper does not answer, does not end the goal after a
  ///   cancel request, or ROS shuts down during the grip: then the fingers may still move.
  Outcome close(double object_width_m, double force_n, const CancelCheck & canceled) override;

  /// @brief Sends the gap with a negative force, which makes the gripper only move.
  /// @throws std::runtime_error as `close()`.
  Outcome open_to(double gap_m, const CancelCheck & canceled) override;

private:
  using GripperCommand = control_msgs::action::GripperCommand;
  using Clock = std::chrono::steady_clock;

  /// One gap from `joint_states` and when it arrived.
  struct GapSample
  {
    double gap_m;
    Clock::time_point received;
  };

  void on_joint_state(const sensor_msgs::msg::JointState & message);
  /// The first gap that arrives from now on, or nothing after the state timeout.
  std::optional<double> next_gap_m();
  /// Sends a command and waits for its end; nothing, with `failure` set, if nothing was sent.
  std::optional<WaitedGoal<GripperCommand>> command(
    double position_m, double max_effort_n, const CancelCheck & canceled, Outcome & failure);

  rclcpp::Node::SharedPtr node_;
  std::string joint_name_;
  GripperCommandTiming timing_;
  /// For messages: "the gripper action <action>".
  std::string server_name_;
  rclcpp_action::Client<GripperCommand>::SharedPtr client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;

  std::mutex state_mutex_;
  std::optional<GapSample> latest_sample_;
};

}  // namespace manipulation_skill_server
