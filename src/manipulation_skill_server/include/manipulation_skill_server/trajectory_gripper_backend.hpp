#pragma once

#include <chrono>
#include <cstdint>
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

/// @brief Timing of `TrajectoryGripperBackend`; the defaults suit the simulated gripper.
///
/// Not ROS parameters: an operator has no reason to change them, and the tests pass faster ones.
struct TrajectoryGripperTiming
{
  /// The fingers count as stopped once the gap stays within `stall_distance_m` this long.
  std::chrono::duration<double> stall_time{0.3};
  double stall_distance_m{0.0005};
  /// How long a grip keeps pressing an object: the time of the hold point of its trajectory.
  std::chrono::duration<double> hold{3600.0};
  /// For the action server to appear, for its answer to a goal, and for the fingers to stop
  /// after a cancel request.
  std::chrono::duration<double> answer_timeout{5.0};
  /// Time over the planned travel time before the backend stops the fingers.
  std::chrono::duration<double> timeout_margin{5.0};
  /// A gap older than this from `joint_states` counts as unknown.
  std::chrono::duration<double> state_timeout{1.0};
};

/// @brief A gripper whose controller is a `JointTrajectoryController` on the gap joint.
///
/// This is the gripper of the LWA 4P in Isaac Sim, until the simulator gets a WSG emulator.
/// The controller follows positions only, so it cannot set a gripping force: the force is what
/// the simulated finger drive makes, and the requested force is only logged.
/// A grip commands the gap to 0 and keeps that goal active for `TrajectoryGripperTiming::hold`, so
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
  /// @brief Creates the action client and subscribes to `joint_states`.
  ///
  /// Parameters: `trajectory_gripper.joint_name` (required), `.action` (default
  /// "gripper_controller/follow_joint_trajectory"), `.speed_mps` (0.05) and `.empty_gap_m`
  /// (0.003); their meaning is in docs/manipulation_skill_server/parameters.md.
  /// @param node The node for the parameters, the action client, the subscription and logging.
  /// @param timing The waits and the stall detection.
  /// @throws std::invalid_argument if a parameter is missing, empty, not positive or not finite.
  explicit TrajectoryGripperBackend(
    rclcpp::Node::SharedPtr node, TrajectoryGripperTiming timing = TrajectoryGripperTiming());

  std::optional<double> gap_m() override;

  /// @brief Closes with a trajectory to gap 0 and a hold point, then waits until the fingers
  /// stop.
  /// @throws std::runtime_error if the controller does not stop after a cancel request or ROS
  ///   shuts down during the grip: then the fingers may still move.
  Outcome close(double object_width_m, double force_n, const CancelCheck & canceled) override;

  /// @brief Opens with a trajectory to the gap and waits for the controller's result.
  /// @throws std::runtime_error if the controller does not answer, does not stop after a cancel
  ///   request, or ROS shuts down during the motion: then the fingers may still move.
  Outcome open_to(double gap_m, const CancelCheck & canceled) override;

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
  /// The latest gap if it is younger than the state timeout.
  std::optional<GapSample> fresh_sample();
  FollowJointTrajectory::Goal make_goal(const std::vector<GapPoint> & points) const;
  std::chrono::duration<double> travel_time(double from_m, double to_m) const;
  Outcome wait_until_fingers_stop(
    const GoalHandle::SharedPtr & handle, double object_width_m,
    std::chrono::duration<double> closing_time, const CancelCheck & canceled);
  Outcome stop_closing(
    const GoalHandle::SharedPtr & handle,
    std::shared_future<GoalHandle::WrappedResult> & result_future, std::uint8_t code,
    const std::string & message);

  rclcpp::Node::SharedPtr node_;
  std::string joint_name_;
  double speed_mps_;
  double empty_gap_m_;
  TrajectoryGripperTiming timing_;
  /// For messages: "the gripper action <action>".
  std::string server_name_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_;

  std::mutex state_mutex_;
  std::optional<GapSample> latest_sample_;
};

}  // namespace manipulation_skill_server
