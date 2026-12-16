#include "manipulation_skill_server/go_to_position.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace manipulation_skill_server
{

namespace
{

using Goal = GoToPosition::Goal;
using Outcome = manipulation_interfaces::msg::Outcome;
using Quaternion = geometry_msgs::msg::Quaternion;

// Accepts quaternions computed in single precision; they are normalized afterwards.
constexpr double UNIT_QUATERNION_TOLERANCE = 1e-3;

double norm(const Quaternion & q)
{
  return std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
}

void normalize(Quaternion & q)
{
  const double length = norm(q);
  q.x /= length;
  q.y /= length;
  q.z /= length;
  q.w /= length;
}

GoToPosition::Result make_result(std::uint8_t code, std::string message)
{
  GoToPosition::Result result;
  result.outcome.code = code;
  result.outcome.message = std::move(message);
  return result;
}

std::optional<std::string> find_candidate_error(const TcpCandidate & candidate, std::size_t index)
{
  if (candidate.id.empty()) {
    return "candidate " + std::to_string(index) + " has an empty id";
  }
  const std::string name = "candidate '" + candidate.id + "'";
  const auto & pose = candidate.tcp_pose;
  if (pose.header.frame_id.empty()) {
    return name + " has an empty frame_id";
  }
  if (pose.header.stamp.sec < 0) {
    return name + " has a negative stamp";
  }
  const auto & p = pose.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return name + " has a non-finite position";
  }
  const double length = norm(pose.pose.orientation);
  if (!std::isfinite(length) || std::abs(length - 1.0) > UNIT_QUATERNION_TOLERANCE) {
    return name + " has an orientation that is not a unit quaternion";
  }
  if (std::isinf(candidate.quality)) {
    return name + " has an infinite quality; use NaN for no estimate";
  }
  return std::nullopt;
}

std::optional<std::string> find_goal_error(const Goal & goal, const NamedPoses & named_poses)
{
  const bool has_candidates = !goal.candidates.empty();
  const bool has_named_target = !goal.named_target.empty();
  if (has_candidates == has_named_target) {
    return "the goal must hold exactly one of candidates and named_target";
  }
  if (goal.profile != Goal::PTP && goal.profile != Goal::LIN) {
    return "unknown profile " + std::to_string(goal.profile);
  }

  if (has_named_target) {
    if (goal.profile != Goal::PTP) {
      return "a named target allows only the PTP profile";
    }
    if (named_poses.count(goal.named_target) == 0) {
      return "unknown named target '" + goal.named_target + "'";
    }
    return std::nullopt;
  }

  std::set<std::string> ids;
  for (std::size_t index = 0; index < goal.candidates.size(); ++index) {
    if (const auto error = find_candidate_error(goal.candidates[index], index)) {
      return error;
    }
    if (!ids.insert(goal.candidates[index].id).second) {
      return "candidate id '" + goal.candidates[index].id + "' is not unique";
    }
  }
  return std::nullopt;
}

// Lower is better; see GoToPositionSettings. A NaN quality is no estimate and counts as 0.
double selection_cost(
  const PlannedMotion & plan, const Goal & goal, const GoToPositionSettings & settings)
{
  if (!std::isfinite(plan.motion_cost)) {
    throw std::logic_error(
      "the motion backend returned a non-finite cost for candidate '" + plan.candidate_id + "'");
  }
  double quality = 0.0;
  if (!goal.candidates.empty()) {
    const auto candidate = std::find_if(
      goal.candidates.begin(), goal.candidates.end(),
      [&plan](const TcpCandidate & c) {return c.id == plan.candidate_id;});
    if (candidate == goal.candidates.end()) {
      throw std::logic_error(
        "the motion backend returned a plan for unknown candidate '" + plan.candidate_id + "'");
    }
    quality = std::isnan(candidate->quality) ? 0.0 : candidate->quality;
  }
  return settings.motion_cost_weight * plan.motion_cost - settings.quality_weight * quality;
}

}  // namespace

void GoToPositionSettings::validate() const
{
  if (!std::isfinite(planning_budget.count()) || planning_budget.count() <= 0.0) {
    throw std::invalid_argument("the planning budget must be positive and finite");
  }
  for (const double weight : {motion_cost_weight, quality_weight}) {
    if (!std::isfinite(weight) || weight < 0.0) {
      throw std::invalid_argument("the selection weights must be finite and not negative");
    }
  }
}

GoToPosition::Result go_to_position(
  Goal goal, MotionBackend & motion, const NamedPoses & named_poses,
  const GoToPositionSettings & settings, const CancelCheck & canceled)
{
  if (const auto error = find_goal_error(goal, named_poses)) {
    return make_result(Outcome::INVALID_GOAL, *error);
  }

  PlanResult planned;
  if (!goal.named_target.empty()) {
    planned =
      motion.plan_to_joints(named_poses.at(goal.named_target), settings.planning_budget, canceled);
  } else {
    for (TcpCandidate & candidate : goal.candidates) {
      normalize(candidate.tcp_pose.pose.orientation);
    }
    planned =
      motion.plan_to_candidates(goal.candidates, goal.profile, settings.planning_budget, canceled);
  }

  // Checked first: a backend that stopped planning on cancellation may return no plan.
  if (canceled()) {
    return make_result(Outcome::CANCELED, "canceled before the motion started");
  }
  if (planned.plans.empty()) {
    return make_result(
      Outcome::PLANNING_FAILED, planned.message.empty() ? "no feasible plan" : planned.message);
  }

  // Strict comparison: of equal costs, the plan the backend listed first wins.
  const PlannedMotion * best = nullptr;
  double best_cost = 0.0;
  for (const auto & plan : planned.plans) {
    const double cost = selection_cost(*plan, goal, settings);
    if (best == nullptr || cost < best_cost) {
      best = plan.get();
      best_cost = cost;
    }
  }

  const ExecutionResult executed = motion.execute(*best, canceled);
  GoToPosition::Result result;
  switch (executed.status) {
    case ExecutionStatus::Succeeded:
      result = make_result(Outcome::SUCCESS, executed.message);
      break;
    case ExecutionStatus::Canceled:
      result = make_result(Outcome::CANCELED, executed.message);
      break;
    case ExecutionStatus::Failed:
      result = make_result(Outcome::EXECUTION_FAILED, executed.message);
      break;
  }
  result.selected_candidate_id = best->candidate_id;
  return result;
}

}  // namespace manipulation_skill_server
