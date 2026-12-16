#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/motion_backend.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server::test
{

/// @brief The cancel request of a test's caller.
struct CancelFlag
{
  std::atomic<bool> requested{false};

  /// A check that reads this flag; the flag must outlive it.
  CancelCheck check()
  {
    return [this]() {return requested.load();};
  }
};

/// @brief A motion backend with scripted plans and execution, recording its calls.
class FakeMotionBackend : public MotionBackend
{
public:
  // Script.
  /// Feasible candidates by id with their motion cost, returned in this order.
  std::vector<std::pair<std::string, double>> candidate_costs;
  /// The cost of the joint-space plan; empty means no plan.
  std::optional<double> joint_plan_cost{1.0};
  std::string planning_message;
  ExecutionResult execution_result{ExecutionStatus::Succeeded, ""};
  /// Runs inside planning, for example to cancel or to throw.
  std::function<void()> during_planning;
  /// Runs inside execution, for example to wait for cancellation or to throw;
  /// it may change `execution_result`.
  std::function<void(const CancelCheck &)> during_execution;

  // Record.
  int plan_calls{0};
  std::vector<TcpCandidate> planned_candidates;
  std::uint8_t planned_profile{0};
  JointTarget planned_joints;
  std::chrono::duration<double> planned_budget{0.0};
  std::vector<std::string> executed_ids;

  PlanResult plan_to_candidates(
    const std::vector<TcpCandidate> & candidates, std::uint8_t profile,
    std::chrono::duration<double> budget, const CancelCheck &) override
  {
    ++plan_calls;
    planned_candidates = candidates;
    planned_profile = profile;
    planned_budget = budget;
    if (during_planning) {
      during_planning();
    }
    PlanResult result;
    for (const auto & [id, cost] : candidate_costs) {
      result.plans.push_back(make_plan(id, cost));
    }
    result.message = planning_message;
    return result;
  }

  PlanResult plan_to_joints(
    const JointTarget & target, std::chrono::duration<double> budget, const CancelCheck &) override
  {
    ++plan_calls;
    planned_joints = target;
    planned_budget = budget;
    if (during_planning) {
      during_planning();
    }
    PlanResult result;
    if (joint_plan_cost) {
      result.plans.push_back(make_plan("", *joint_plan_cost));
    }
    result.message = planning_message;
    return result;
  }

  ExecutionResult execute(const PlannedMotion & motion, const CancelCheck & canceled) override
  {
    executed_ids.push_back(motion.candidate_id);
    if (during_execution) {
      during_execution(canceled);
    }
    return execution_result;
  }

private:
  static std::unique_ptr<PlannedMotion> make_plan(const std::string & id, double cost)
  {
    auto plan = std::make_unique<PlannedMotion>();
    plan->candidate_id = id;
    plan->motion_cost = cost;
    return plan;
  }
};

/// @brief A gripper backend with a scripted gap and scripted ends, recording its calls.
class FakeGripperBackend : public GripperBackend
{
public:
  // Script.
  /// The gap `gap_m()` returns; empty means the state is unknown.
  std::optional<double> gap{0.05};
  ClosingResult grip_result{ClosingStatus::Holding, "holding"};
  ExecutionResult open_result{ExecutionStatus::Succeeded, ""};
  /// Runs inside `close()` and `open_to()`, for example to wait for cancellation or to throw.
  std::function<void(const CancelCheck &)> during_motion;

  // Record.
  int close_calls{0};
  double closed_width_m{0.0};
  double closed_force_n{0.0};
  std::vector<double> opened_to_m;

  std::optional<double> gap_m() override {return gap;}

  ClosingResult close(double object_width_m, double force_n, const CancelCheck & canceled) override
  {
    ++close_calls;
    closed_width_m = object_width_m;
    closed_force_n = force_n;
    if (during_motion) {
      during_motion(canceled);
    }
    return grip_result;
  }

  ExecutionResult open_to(double gap_m, const CancelCheck & canceled) override
  {
    opened_to_m.push_back(gap_m);
    if (during_motion) {
      during_motion(canceled);
    }
    return open_result;
  }
};

/// @brief Settings close to the WSG 50 on the LWA 4P.
inline GripperSettings wsg_settings()
{
  GripperSettings settings;
  settings.max_gap_m = 0.0895;
  settings.open_gap_m = 0.085;
  settings.min_force_n = 5.0;
  settings.max_force_n = 80.0;
  settings.default_force_n = 35.0;
  settings.gap_tolerance_m = 0.002;
  return settings;
}

}  // namespace manipulation_skill_server::test
