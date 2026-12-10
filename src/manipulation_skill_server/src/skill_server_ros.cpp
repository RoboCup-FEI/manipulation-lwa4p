#include "manipulation_skill_server/skill_server_ros.hpp"

#include <chrono>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "manipulation_skill_server/conversions.hpp"
#include "manipulation_skill_server/goal_context.hpp"
#include "manipulation_skill_server/grip_task.hpp"
#include "manipulation_skill_server/parameters.hpp"
#include "manipulation_skill_server/release_task.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_action/create_server.hpp"

namespace manipulation_skill_server
{

namespace
{

// MoveIt's default allowed planning time; here it is shared by all candidates of one goal.
constexpr double DEFAULT_PLANNING_BUDGET_S = 5.0;
// The goal tolerance of gripper_joint in the controllers of the LWA 4P's WSG 50.
constexpr double DEFAULT_GAP_TOLERANCE_M = 0.002;

/// Every goal is accepted, so it ends with an Outcome; while busy, the runner ends it with BUSY.
template<typename ActionT, typename OnAcceptedT>
typename rclcpp_action::Server<ActionT>::SharedPtr create_accepting_server(
  const rclcpp::Node::SharedPtr & node, const std::string & name, OnAcceptedT on_accepted)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  return rclcpp_action::create_server<ActionT>(
    node, name,
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;}, on_accepted);
}

GripperSettings load_gripper_settings(rclcpp::Node & node)
{
  const auto force_range = required_parameter<std::vector<double>>(node, "gripper.force_range_n");
  if (force_range.size() != 2) {
    throw std::invalid_argument("gripper.force_range_n must hold [minimum, maximum]");
  }
  return GripperSettings(
    required_parameter<double>(node, "gripper.max_gap_m"),
    required_parameter<double>(node, "gripper.open_gap_m"),
    ForceRange{force_range[0], force_range[1]},
    required_parameter<double>(node, "gripper.default_force_n"),
    parameter<double>(node, "gripper.gap_tolerance_m", DEFAULT_GAP_TOLERANCE_M));
}

GoToPositionSettings load_go_to_position_settings(rclcpp::Node & node)
{
  const SelectionWeights defaults;
  SelectionWeights weights;
  weights.motion_cost =
    parameter<double>(node, "go_to_position.selection_weights.motion_cost", defaults.motion_cost);
  weights.quality =
    parameter<double>(node, "go_to_position.selection_weights.quality", defaults.quality);
  const double budget_s =
    parameter<double>(node, "go_to_position.planning_budget_s", DEFAULT_PLANNING_BUDGET_S);
  return GoToPositionSettings(std::chrono::duration<double>(budget_s), weights);
}

NamedPoseTable load_named_poses(rclcpp::Node & node)
{
  const auto names = parameter<std::vector<std::string>>(node, "named_poses.names", {});
  const auto joint_names = parameter<std::vector<std::string>>(node, "named_poses.joint_names", {});

  std::map<std::string, JointTarget> poses;
  for (const std::string & name : names) {
    const std::string key = "named_poses." + name;
    const auto positions = parameter<std::vector<double>>(node, key, {});
    if (positions.size() != joint_names.size()) {
      throw std::invalid_argument(
        key + " has " + std::to_string(positions.size()) + " positions for " +
        std::to_string(joint_names.size()) + " joints in named_poses.joint_names");
    }
    JointTarget target;
    for (std::size_t index = 0; index < joint_names.size(); ++index) {
      target[joint_names[index]] = positions[index];
    }
    if (target.size() != joint_names.size()) {
      throw std::invalid_argument("named_poses.joint_names lists a joint twice");
    }
    if (!poses.emplace(name, std::move(target)).second) {
      throw std::invalid_argument("named_poses.names lists '" + name + "' twice");
    }
  }
  return NamedPoseTable(std::move(poses));
}

}  // namespace

SkillServer::SkillServer(
  rclcpp::Node::SharedPtr node, std::unique_ptr<MotionBackend> motion,
  std::unique_ptr<GripperBackend> gripper)
: node_(std::move(node)),
  motion_(std::move(motion)),
  gripper_(std::move(gripper)),
  go_to_position_settings_(load_go_to_position_settings(*node_)),
  gripper_settings_(load_gripper_settings(*node_)),
  named_poses_(load_named_poses(*node_))
{
  if (!motion_ || !gripper_) {
    throw std::invalid_argument("the skill server needs a motion and a gripper backend");
  }

  go_to_position_server_ = create_accepting_server<GoToPosition>(
    node_, "go_to_position",
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<GoToPosition>> goal_handle) {
      on_go_to_position_accepted(goal_handle);
    });
  grip_server_ = create_accepting_server<Grip>(
    node_, "grip", [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Grip>> goal_handle) {
      on_grip_accepted(goal_handle);
    });
  release_server_ = create_accepting_server<Release>(
    node_, "release",
    [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Release>> goal_handle) {
      on_release_accepted(goal_handle);
    });

  RCLCPP_INFO(
    node_->get_logger(), "go_to_position, grip and release ready, planning budget %.2f s",
    go_to_position_settings_.planning_budget().count());
}

SkillServer::~SkillServer()
{
  // Before the members are destroyed: the runner's destructor waits for the running task,
  // which stops the arm once it sees the cancellation.
  stopping_->store(true);
}

void SkillServer::on_go_to_position_accepted(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<GoToPosition>> & goal_handle)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(
    node_->get_logger(), "goal %s: go_to_position, %zu candidates, named target '%s'",
    rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), goal->candidates.size(),
    goal->named_target.c_str());

  auto context = std::make_unique<GoalContext<GoToPosition, GoToPositionResult>>(
    goal_handle, stopping_, node_->get_logger());
  runner_.submit(std::make_unique<GoToPositionTask>(
    std::move(context), to_request(*goal), *motion_, named_poses_, go_to_position_settings_));
}

void SkillServer::on_grip_accepted(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<Grip>> & goal_handle)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(
    node_->get_logger(), "goal %s: grip, width %.4f m, force %.1f N",
    rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), goal->width_m, goal->max_force_n);

  auto context =
    std::make_unique<GoalContext<Grip, GripResult>>(goal_handle, stopping_, node_->get_logger());
  runner_.submit(std::make_unique<GripTask>(
    std::move(context), to_request(*goal), *gripper_, gripper_settings_));
}

void SkillServer::on_release_accepted(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<Release>> & goal_handle)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(
    node_->get_logger(), "goal %s: release, width %.4f m",
    rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), goal->width_m);

  auto context = std::make_unique<GoalContext<Release, ReleaseResult>>(
    goal_handle, stopping_, node_->get_logger());
  runner_.submit(std::make_unique<ReleaseTask>(
    std::move(context), to_request(*goal), *gripper_, gripper_settings_));
}

}  // namespace manipulation_skill_server
