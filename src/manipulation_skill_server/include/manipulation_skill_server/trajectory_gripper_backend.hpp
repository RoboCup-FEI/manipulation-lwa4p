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

/// @brief Settings of `TrajectoryGripperBackend`.
struct TrajectoryGripperOptions
{
  /// The joint whose position is the fingertip gap in metres.
  std::string joint_name;
  /// The `FollowJointTrajectory` action of the gripper's controller, relative to the node.
  std::string action{"gripper_controller/follow_joint_trajectory"};
  /// The `JointState` topic that carries the gap, relative to the node.
  std::string joint_states_topic{"joint_states"};
  /// How fast the commanded gap changes, in m/s.
  double speed_mps{0.05};
  /// A grip whose fingers stop at or below this gap closed on nothing.
  double empty_gap_m{0.003};
  /// The fingers count as stopped after moving less than `stall_distance_m` for this long.
  std::chrono::duration<double> stall_time{0.3};
  double stall_distance_m{0.0005};
  /// How long a grip keeps pressing; the next gripper command ends it earlier.
  std::chrono::duration<double> hold{3600.0};
  /// For the action server to appear, for its answer, and for it to stop after a cancel.
  std::chrono::duration<double> answer_timeout{5.0};
  /// Time over the commanded duration before a motion counts as failed.
  std::chrono::duration<double> timeout_margin{5.0};
  /// A gap older than this counts as unknown.
  std::chrono::duration<double> state_timeout{1.0};
};

/// @brief Reads the options from the parameters `gripper.trajectory.*`.
/// @param node The node.
/// @return The options; `joint_name` is required, the rest have the defaults above.
/// @throws std::invalid_argument if `gripper.trajectory.joint_name` is not set.
TrajectoryGripperOptions load_trajectory_gripper_options(rclcpp::Node & node);

/// @brief A gripper whose controller is a `JointTrajectoryController` on the gap joint.
///
/// This is the gripper of the LWA 4P in Isaac Sim, until the simulator gets a WSG emulator.
/// The controller follows positions only, so it cannot set a gripping force: the force is what
/// the simulated finger drive makes, and the requested force is only logged.
/// A grip commands the gap to 0 and keeps that goal active for `hold`, so the fingers keep
/// pressing an object while the arm moves; holding is detected from `joint_states`, when the
/// fingers stop above `empty_gap_m`. The controller's `goal_time` does not end the grip early,
/// since it counts only after the last trajectory point.
/// The node's executor must spin in another thread.
class TrajectoryGripperBackend : public GripperBackend
{
public:
  /// @param node The node for the action client, the subscription and logging.
  /// @param options The settings.
  /// @throws std::invalid_argument if a setting is empty, not positive or not finite.
  TrajectoryGripperBackend(rclcpp::Node::SharedPtr node, TrajectoryGripperOptions options);

  std::optional<double> gap_m() override;

  GripExecution close(
    double object_width_m, double force_n, const CancellationToken & cancellation) override;

  ExecutionResult open_to(double gap_m, const CancellationToken & cancellation) override;

private:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using Clock = std::chrono::steady_clock;

  /// One point of the gap trajectory: the gap and its time from the start.
  struct GapPoint
  {
    double gap_m;
    std::chrono::duration<double> time;
  };

  void on_joint_state(const sensor_msgs::msg::JointState & message);
  FollowJointTrajectory::Goal make_goal(const std::vector<GapPoint> & points) const;
  std::chrono::duration<double> travel_time(double from_m, double to_m) const;
  GripExecution stop_grip(
    const GoalHandle::SharedPtr & handle,
    std::shared_future<GoalHandle::WrappedResult> & result_future, GripStatus status,
    const std::string & message);

  rclcpp::Node::SharedPtr node_;
  TrajectoryGripperOptions options_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;

  std::mutex state_mutex_;
  std::optional<double> latest_gap_m_;
  Clock::time_point latest_gap_time_;
};

}  // namespace manipulation_skill_server
