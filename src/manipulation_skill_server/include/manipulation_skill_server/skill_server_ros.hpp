#pragma once

#include <atomic>
#include <memory>

#include "manipulation_skill_server/busy_task_runner.hpp"
#include "manipulation_skill_server/go_to_position.hpp"
#include "manipulation_skill_server/grip.hpp"
#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/motion_backend.hpp"
#include "manipulation_skill_server/release.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_action/server.hpp"

namespace manipulation_skill_server
{

/// @brief The ROS interface of the skill server: parameters and the actions `go_to_position`,
/// `grip` and `release`.
///
/// It holds no logic: it hands every goal to one `BusyTaskRunner`, so a goal of any action that
/// arrives while another one runs ends with `BUSY`.
/// The goal status agrees with the outcome code, as `Outcome.msg` requires: `SUCCEEDED` with
/// `SUCCESS`, `CANCELED` with `CANCELED`, `ABORTED` with every other code.
/// It does not inherit from `rclcpp::Node`, so the MTC backend can share the node, which
/// needs the node's `shared_ptr` while it is constructed.
class SkillServer
{
public:
  /// @brief Reads the parameters and starts the action servers.
  /// @param node The node for parameters, logging and the action servers.
  /// @param motion The motion backend.
  /// @param gripper The gripper backend.
  /// @throws std::invalid_argument if a parameter or a backend is missing or invalid.
  SkillServer(
    rclcpp::Node::SharedPtr node, std::unique_ptr<MotionBackend> motion,
    std::unique_ptr<GripperBackend> gripper);

  /// @brief Cancels the running goal and waits until it returns.
  ///
  /// The caller of that goal gets no result: the action server is already gone.
  ~SkillServer();

  SkillServer(const SkillServer &) = delete;
  SkillServer & operator=(const SkillServer &) = delete;

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<MotionBackend> motion_;
  std::unique_ptr<GripperBackend> gripper_;
  GoToPositionSettings go_to_position_settings_;
  GripperSettings gripper_settings_;
  NamedPoses named_poses_;
  std::shared_ptr<std::atomic<bool>> stopping_ = std::make_shared<std::atomic<bool>>(false);
  // After everything a goal uses: the destructor waits for the running goal first.
  BusyTaskRunner runner_;
  // Last: destroyed first, so no goal arrives while the members above are destroyed.
  rclcpp_action::Server<GoToPosition>::SharedPtr go_to_position_server_;
  rclcpp_action::Server<Grip>::SharedPtr grip_server_;
  rclcpp_action::Server<Release>::SharedPtr release_server_;
};

}  // namespace manipulation_skill_server
