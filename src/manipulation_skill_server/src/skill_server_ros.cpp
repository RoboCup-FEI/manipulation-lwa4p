#include "manipulation_skill_server/skill_server_ros.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "manipulation_skill_server/parameters.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_action/create_server.hpp"

namespace manipulation_skill_server
{

namespace
{

using Outcome = manipulation_interfaces::msg::Outcome;

/// For logs: the constant name of an outcome code in `Outcome.msg`.
const char * outcome_name(std::uint8_t code)
{
  switch (code) {
    case Outcome::SUCCESS:
      return "SUCCESS";
    case Outcome::CANCELED:
      return "CANCELED";
    case Outcome::INVALID_GOAL:
      return "INVALID_GOAL";
    case Outcome::BUSY:
      return "BUSY";
    case Outcome::PLANNING_FAILED:
      return "PLANNING_FAILED";
    case Outcome::GRIP_FAILED:
      return "GRIP_FAILED";
    case Outcome::EXECUTION_FAILED:
      return "EXECUTION_FAILED";
    case Outcome::INTERNAL_ERROR:
      return "INTERNAL_ERROR";
  }
  return "UNKNOWN";
}

/// Logs the result and ends the goal with the status that agrees with its outcome code.
template<typename ActionT>
void deliver(
  rclcpp_action::ServerGoalHandle<ActionT> & goal_handle, const typename ActionT::Result & result,
  const rclcpp::Logger & logger)
{
  const Outcome & outcome = result.outcome;
  const auto goal_id = rclcpp_action::to_string(goal_handle.get_goal_id());
  if (outcome.code == Outcome::SUCCESS) {
    RCLCPP_INFO(logger, "goal %s: SUCCESS %s", goal_id.c_str(), outcome.message.c_str());
  } else {
    RCLCPP_WARN(
      logger, "goal %s: %s %s", goal_id.c_str(), outcome_name(outcome.code),
      outcome.message.c_str());
  }

  try {
    auto ros_result = std::make_shared<typename ActionT::Result>(result);
    if (outcome.code == Outcome::SUCCESS) {
      goal_handle.succeed(ros_result);
    } else if (outcome.code == Outcome::CANCELED && goal_handle.is_canceling()) {
      goal_handle.canceled(ros_result);
    } else {
      // Also CANCELED without a cancel request: ROS allows the CANCELED status only then.
      goal_handle.abort(ros_result);
    }
  } catch (const std::exception & exception) {
    // The runner's deliver functions must not throw; the caller does not get this result.
    RCLCPP_ERROR(
      logger, "goal %s: could not deliver the result: %s", goal_id.c_str(), exception.what());
  }
}

/// What an action does with a goal, on the runner's worker thread.
template<typename ActionT>
using Work =
  std::function<typename ActionT::Result(const typename ActionT::Goal &, const CancelCheck &)>;

/// The runner's job for one accepted goal. A server shutdown cancels the goal too.
template<typename ActionT>
BusyTaskRunner::Job make_job(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> & handle,
  const Work<ActionT> & work, const std::shared_ptr<const std::atomic<bool>> & stopping,
  const rclcpp::Logger & logger)
{
  const CancelCheck canceled = [handle, stopping]() {
      return handle->is_canceling() || stopping->load();
    };
  auto result = std::make_shared<typename ActionT::Result>();
  BusyTaskRunner::Job job;
  job.run = [handle, work, canceled, result]() {*result = work(*handle->get_goal(), canceled);};
  job.deliver = [handle, result, logger]() {deliver<ActionT>(*handle, *result, logger);};
  job.deliver_outcome = [handle, logger](const Outcome & outcome) {
      typename ActionT::Result outcome_only;
      outcome_only.outcome = outcome;
      deliver<ActionT>(*handle, outcome_only, logger);
    };
  return job;
}

/// Starts an action server that accepts every goal and hands it to the runner, so every goal
/// ends with an Outcome; while busy, the runner ends it with BUSY.
template<typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr create_server(
  const rclcpp::Node::SharedPtr & node, const std::string & name, BusyTaskRunner & runner,
  const std::shared_ptr<const std::atomic<bool>> & stopping, Work<ActionT> work)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  const rclcpp::Logger logger = node->get_logger();

  auto on_accepted = [&runner, stopping, work, logger, name](std::shared_ptr<GoalHandle> handle) {
      const auto goal_id = rclcpp_action::to_string(handle->get_goal_id());
      const auto goal = to_yaml(*handle->get_goal(), true);
      RCLCPP_INFO(logger, "goal %s: %s %s", goal_id.c_str(), name.c_str(), goal.c_str());
      runner.submit(make_job<ActionT>(handle, work, stopping, logger));
    };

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
  GripperSettings settings;
  settings.max_gap_m = required_parameter<double>(node, "gripper.max_gap_m");
  settings.open_gap_m = required_parameter<double>(node, "gripper.open_gap_m");
  settings.min_force_n = force_range[0];
  settings.max_force_n = force_range[1];
  settings.default_force_n = required_parameter<double>(node, "gripper.default_force_n");
  settings.gap_tolerance_m =
    parameter<double>(node, "gripper.gap_tolerance_m", settings.gap_tolerance_m);
  settings.validate();
  return settings;
}

GoToPositionSettings load_go_to_position_settings(rclcpp::Node & node)
{
  GoToPositionSettings settings;
  settings.planning_budget = std::chrono::duration<double>(
    parameter<double>(node, "go_to_position.planning_budget_s", settings.planning_budget.count()));
  settings.motion_cost_weight = parameter<double>(
    node, "go_to_position.selection_weights.motion_cost", settings.motion_cost_weight);
  settings.quality_weight =
    parameter<double>(node, "go_to_position.selection_weights.quality", settings.quality_weight);
  settings.validate();
  return settings;
}

NamedPoses load_named_poses(rclcpp::Node & node)
{
  const auto names = parameter<std::vector<std::string>>(node, "named_poses.names", {});
  const auto joint_names = parameter<std::vector<std::string>>(node, "named_poses.joint_names", {});
  if (!names.empty() && joint_names.empty()) {
    throw std::invalid_argument("named_poses.joint_names must not be empty");
  }
  for (const std::string & joint : joint_names) {
    if (joint.empty()) {
      throw std::invalid_argument("named_poses.joint_names has an empty name");
    }
  }

  NamedPoses poses;
  for (const std::string & name : names) {
    if (name.empty()) {
      throw std::invalid_argument("named_poses.names has an empty name");
    }
    const std::string key = "named_poses." + name;
    const auto positions = parameter<std::vector<double>>(node, key, {});
    if (positions.size() != joint_names.size()) {
      throw std::invalid_argument(
        key + " has " + std::to_string(positions.size()) + " positions for " +
        std::to_string(joint_names.size()) + " joints in named_poses.joint_names");
    }
    JointTarget target;
    for (std::size_t index = 0; index < joint_names.size(); ++index) {
      if (!std::isfinite(positions[index])) {
        throw std::invalid_argument(key + " has a non-finite position");
      }
      target[joint_names[index]] = positions[index];
    }
    if (target.size() != joint_names.size()) {
      throw std::invalid_argument("named_poses.joint_names lists a joint twice");
    }
    if (!poses.emplace(name, std::move(target)).second) {
      throw std::invalid_argument("named_poses.names lists '" + name + "' twice");
    }
  }
  return poses;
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

  go_to_position_server_ = create_server<GoToPosition>(
    node_, "go_to_position", runner_, stopping_,
    [this](const GoToPosition::Goal & goal, const CancelCheck & canceled) {
      return go_to_position(goal, *motion_, named_poses_, go_to_position_settings_, canceled);
    });
  grip_server_ = create_server<Grip>(
    node_, "grip", runner_, stopping_,
    [this](const Grip::Goal & goal, const CancelCheck & canceled) {
      return grip(goal, *gripper_, gripper_settings_, canceled);
    });
  release_server_ = create_server<Release>(
    node_, "release", runner_, stopping_,
    [this](const Release::Goal & goal, const CancelCheck & canceled) {
      return release(goal, *gripper_, gripper_settings_, canceled);
    });

  RCLCPP_INFO(
    node_->get_logger(), "go_to_position, grip and release ready, planning budget %.2f s",
    go_to_position_settings_.planning_budget.count());
}

SkillServer::~SkillServer()
{
  // Before the members are destroyed: the runner's destructor waits for the running goal,
  // which stops the arm once it sees the cancel request.
  stopping_->store(true);
}

}  // namespace manipulation_skill_server
