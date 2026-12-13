#pragma once

#include <chrono>
#include <future>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "manipulation_skill_server/gripper_backend.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp_action/client.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace manipulation_skill_server
{

/// @brief A gripper whose controller is a `JointTrajectoryController` on the gap joint.
///
/// This is the gripper of the LWA 4P in Isaac Sim, until the simulator gets a WSG emulator.
/// The controller follows positions only, so it cannot set a gripping force: the force is what
/// the simulated finger drive makes, and the requested force is only logged.
/// A grip commands the gap to 0 and keeps that goal active for `trajectory_gripper.hold_s`, so
/// the fingers keep pressing an object while the arm moves; holding is detected from
/// `joint_states` received after the command, when the fingers stop above
/// `trajectory_gripper.empty_gap_m`. A gap that is not finite counts as unknown. The
/// controller's `goal_time` does not end the grip early, since it counts only after the last
/// trajectory point.
/// The node's executor must spin while the backend waits for the controller: the client and
/// the subscription live on the node.
class TrajectoryGripperBackend : public GripperBackend
{
public:
  /// @brief Creates the action client and subscribes to the joint states.
  ///
  /// Parameters: `trajectory_gripper.joint_name` (required), `.action` (default
  /// "gripper_controller/follow_joint_trajectory"), `.joint_states_topic` (default
  /// "joint_states"), `.speed_mps` (0.05), `.empty_gap_m` (0.003), `.stall_time_s` (0.3),
  /// `.stall_distance_m` (0.0005), `.hold_s` (3600), `.answer_timeout_s` (5),
  /// `.timeout_margin_s` (5) and `.state_timeout_s` (1); their meaning is in the README.
  /// @param node The node for the parameters, the action client, the subscription and logging.
  /// @throws std::invalid_argument if a parameter is missing, empty, not positive or not finite.
  explicit TrajectoryGripperBackend(rclcpp::Node::SharedPtr node);

  std::optional<double> gap_m() override;

  /// @brief Closes with a trajectory to gap 0 and a hold point, then waits until the fingers
  /// stop.
  /// @throws std::runtime_error if the controller does not stop after a cancel request or ROS
  ///   shuts down during the grip: then the fingers may still move.
  ClosingResult close(
    double object_width_m, double force_n, const CancellationToken & cancellation) override;

  /// @brief Opens with a trajectory to the gap and waits for the controller's result.
  /// @throws std::runtime_error if the controller does not answer, does not stop after a cancel
  ///   request, or ROS shuts down during the motion: then the fingers may still move.
  ExecutionResult open_to(double gap_m, const CancellationToken & cancellation) override;

private:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using Clock = std::chrono::steady_clock;

  /// One gap from `joint_states` and when it arrived.
  struct GapSample
  {
    double gap_m;
    Clock::time_point received;
  };

  /// One point of the gap trajectory: the gap and its time from the start.
  struct GapPoint
  {
    double gap_m;
    std::chrono::duration<double> time;
  };

  void on_joint_state(const sensor_msgs::msg::JointState & message);
  /// The latest gap if it is younger than `state_timeout_`.
  std::optional<GapSample> fresh_sample();
  FollowJointTrajectory::Goal make_goal(const std::vector<GapPoint> & points) const;
  std::chrono::duration<double> travel_time(double from_m, double to_m) const;
  ClosingResult wait_until_fingers_stop(
    const GoalHandle::SharedPtr & handle, double object_width_m,
    std::chrono::duration<double> closing_time, const CancellationToken & cancellation);
  ClosingResult stop_closing(
    const GoalHandle::SharedPtr & handle,
    std::shared_future<GoalHandle::WrappedResult> & result_future, ClosingStatus status,
    const std::string & message);

  rclcpp::Node::SharedPtr node_;
  std::string joint_name_;
  std::string action_;
  double speed_mps_;
  double empty_gap_m_;
  std::chrono::duration<double> stall_time_;
  double stall_distance_m_;
  std::chrono::duration<double> hold_;
  std::chrono::duration<double> answer_timeout_;
  std::chrono::duration<double> timeout_margin_;
  std::chrono::duration<double> state_timeout_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;

  std::mutex state_mutex_;
  std::optional<GapSample> latest_sample_;
};

}  // namespace manipulation_skill_server
