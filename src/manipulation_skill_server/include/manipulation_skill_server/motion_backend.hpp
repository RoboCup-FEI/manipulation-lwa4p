#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "manipulation_interfaces/msg/tcp_candidate.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server
{

/// @brief Joint positions by joint name: radians for revolute, metres for prismatic joints.
using JointTarget = std::map<std::string, double>;

using TcpCandidate = manipulation_interfaces::msg::TcpCandidate;

/// @brief A feasible motion found by a `MotionBackend`; the backend's subclass holds the plan.
struct PlannedMotion
{
  virtual ~PlannedMotion() = default;

  /// The id of the candidate this motion reaches; empty for a named target.
  std::string candidate_id;
  /// How inconvenient the motion is: finite, lower is better, on the backend's scale.
  double motion_cost{0.0};
};

/// @brief The feasible motions a backend found, or why it found none.
struct PlanResult
{
  /// Non-null, at most one per candidate, in any order; empty when nothing is reachable.
  std::vector<std::unique_ptr<PlannedMotion>> plans;
  /// Why there is no plan, for people and logs; may be set when there are plans, too.
  std::string message;
};

/// @brief How the execution of a motion of the arm or the gripper ended.
enum class ExecutionStatus
{
  Succeeded,  ///< The joints reached the target and are at rest.
  Canceled,   ///< The caller cancelled; the joints stopped on the way and are at rest.
  Failed,     ///< The joints or their controller failed; they stopped on the way and are at rest.
};

/// @brief The end of an execution with a readable cause.
struct ExecutionResult
{
  ExecutionStatus status{ExecutionStatus::Failed};
  std::string message;
};

/// @brief Plans and executes arm motions; implemented by the MoveIt / MTC adapter.
class MotionBackend
{
public:
  virtual ~MotionBackend() = default;

  /// @brief Plans from the current state to every candidate within one shared time budget.
  ///
  /// Returns early with what it has when the caller cancels.
  /// @param candidates Validated candidates: unique ids, frames set, unit quaternions.
  /// @param profile The validated motion profile, `GoToPosition::Goal::PTP` or `LIN`.
  /// @param budget The total planning time for all candidates.
  /// @param canceled Polled during planning.
  /// @return Every feasible motion found.
  virtual PlanResult plan_to_candidates(
    const std::vector<TcpCandidate> & candidates, std::uint8_t profile,
    std::chrono::duration<double> budget, const CancelCheck & canceled) = 0;

  /// @brief Plans a joint-space motion from the current state to joint positions.
  /// @param target Joint positions by joint name.
  /// @param budget The planning time.
  /// @param canceled Polled during planning.
  /// @return The motion with an empty candidate id, or no plan.
  virtual PlanResult plan_to_joints(
    const JointTarget & target, std::chrono::duration<double> budget,
    const CancelCheck & canceled) = 0;

  /// @brief Executes a motion this backend planned and waits until the arm is at rest.
  ///
  /// Stops the arm when the caller cancels.
  /// @param motion A motion returned by this backend.
  /// @param canceled Polled during execution.
  /// @return How the execution ended.
  /// @throws std::runtime_error if the arm is not known to be at rest.
  virtual ExecutionResult execute(const PlannedMotion & motion, const CancelCheck & canceled) = 0;
};

}  // namespace manipulation_skill_server
