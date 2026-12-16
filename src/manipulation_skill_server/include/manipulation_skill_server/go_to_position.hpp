#pragma once

#include <chrono>
#include <map>
#include <string>

#include "manipulation_interfaces/action/go_to_position.hpp"
#include "manipulation_skill_server/motion_backend.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server
{

using GoToPosition = manipulation_interfaces::action::GoToPosition;

/// @brief Joint-space arm poses that callers refer to by name, such as "home".
using NamedPoses = std::map<std::string, JointTarget>;

/// @brief Server configuration of `GoToPosition`.
///
/// The plan ranking is a placeholder until the team settles the formula (consolidation D02):
/// the plan with the lowest `motion_cost_weight * motion_cost - quality_weight * quality` wins.
/// A candidate without a quality estimate (NaN) gets no quality term, as if its quality were 0.
/// Only the ratio of the weights changes which plan wins.
struct GoToPositionSettings
{
  /// The total planning time of one goal, shared by all its candidates.
  std::chrono::duration<double> planning_budget{5.0};
  double motion_cost_weight{1.0};
  double quality_weight{1.0};

  /// @throws std::invalid_argument if the budget is not positive and finite, or a weight is
  ///   negative or not finite.
  void validate() const;
};

/// @brief Moves the TCP to the best reachable candidate, or the arm to a named pose.
///
/// Order: validate the goal, plan, check for cancellation, choose the plan ranked best by the
/// settings' weights, execute it. A goal that breaks the rules of `GoToPosition.action` ends
/// with `INVALID_GOAL` before the backend is called.
/// A failed motion ends the goal with `EXECUTION_FAILED` and is not retried with another
/// candidate: the arm may have stopped anywhere on the path, where the other plans no longer
/// start.
/// @param goal The goal as received.
/// @param motion The motion backend.
/// @param named_poses The configured named poses.
/// @param settings The configuration of this action.
/// @param canceled The caller's cancel request.
/// @return The result to deliver.
/// @throws std::logic_error if the backend returns a plan it was not asked for or with a
///   non-finite cost.
/// @throws Whatever the backend throws.
GoToPosition::Result go_to_position(
  GoToPosition::Goal goal, MotionBackend & motion, const NamedPoses & named_poses,
  const GoToPositionSettings & settings, const CancelCheck & canceled);

}  // namespace manipulation_skill_server
