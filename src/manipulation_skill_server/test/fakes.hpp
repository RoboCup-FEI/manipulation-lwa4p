#pragma once

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/motion_backend.hpp"
#include "manipulation_skill_server/task.hpp"
#include "manipulation_skill_server/types.hpp"

namespace manipulation_skill_server::test
{

/// @brief What the caller of a task sees: the cancel flag it sets and the results it gets.
template<typename ResultT>
class ResultRecord
{
public:
  void request_cancel() {cancel_.store(true);}

  bool cancel_requested() const {return cancel_.load();}

  void add(const ResultT & result)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      results_.push_back(result);
    }
    changed_.notify_all();
    if (on_result) {
      on_result();
    }
  }

  /// Runs on the delivering thread after each result, as a caller reacting to it would.
  /// Set it before the task runs.
  std::function<void()> on_result;

  /// @return true if at least `count` results arrived within the timeout.
  bool wait_for(std::size_t count, std::chrono::milliseconds timeout = std::chrono::seconds(5))
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, timeout, [this, count]() {return results_.size() >= count;});
  }

  std::vector<ResultT> results() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return results_;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<ResultT> results_;
  std::atomic<bool> cancel_{false};
};

/// @brief A context that writes into a `ResultRecord` the test keeps.
template<typename ResultT>
class FakeTaskContext : public TaskContext<ResultT>
{
public:
  explicit FakeTaskContext(std::shared_ptr<ResultRecord<ResultT>> record)
  : record_(std::move(record))
  {
  }

  bool cancel_requested() const override {return record_->cancel_requested();}

  void finish(const ResultT & result) override {record_->add(result);}

private:
  std::shared_ptr<ResultRecord<ResultT>> record_;
};

class FakePlannedMotion : public PlannedMotion
{
public:
  FakePlannedMotion(std::string candidate_id, double motion_cost)
  : PlannedMotion(std::move(candidate_id), motion_cost)
  {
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
  std::function<void(const CancellationToken &)> during_execution;

  // Record.
  int plan_calls{0};
  std::vector<TcpCandidate> planned_candidates;
  MotionProfile planned_profile{MotionProfile::Ptp};
  JointTarget planned_joints;
  std::chrono::duration<double> planned_budget{0.0};
  std::vector<std::string> executed_ids;

  PlanResult plan_to_candidates(
    const std::vector<TcpCandidate> & candidates, MotionProfile profile,
    std::chrono::duration<double> budget, const CancellationToken &) override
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
      result.plans.push_back(std::make_unique<FakePlannedMotion>(id, cost));
    }
    result.message = planning_message;
    return result;
  }

  PlanResult plan_to_joints(
    const JointTarget & target, std::chrono::duration<double> budget,
    const CancellationToken &) override
  {
    ++plan_calls;
    planned_joints = target;
    planned_budget = budget;
    if (during_planning) {
      during_planning();
    }
    PlanResult result;
    if (joint_plan_cost) {
      result.plans.push_back(std::make_unique<FakePlannedMotion>("", *joint_plan_cost));
    }
    result.message = planning_message;
    return result;
  }

  ExecutionResult execute(
    const PlannedMotion & motion, const CancellationToken & cancellation) override
  {
    executed_ids.push_back(motion.candidate_id());
    if (during_execution) {
      during_execution(cancellation);
    }
    return execution_result;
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
  std::function<void(const CancellationToken &)> during_motion;

  // Record.
  int close_calls{0};
  double closed_width_m{0.0};
  double closed_force_n{0.0};
  std::vector<double> opened_to_m;

  std::optional<double> gap_m() override {return gap;}

  ClosingResult close(
    double object_width_m, double force_n, const CancellationToken & cancellation) override
  {
    ++close_calls;
    closed_width_m = object_width_m;
    closed_force_n = force_n;
    if (during_motion) {
      during_motion(cancellation);
    }
    return grip_result;
  }

  ExecutionResult open_to(double gap_m, const CancellationToken & cancellation) override
  {
    opened_to_m.push_back(gap_m);
    if (during_motion) {
      during_motion(cancellation);
    }
    return open_result;
  }
};

/// @brief Settings close to the WSG 50 on the LWA 4P.
inline GripperSettings wsg_settings()
{
  return GripperSettings(0.0895, 0.085, ForceRange{5.0, 80.0}, 35.0, 0.002);
}

/// Runs a task as the runner does and returns the one result it adds to the record.
template<typename TaskT, typename ResultT, typename RequestT>
ResultT run_task(
  RequestT request, FakeGripperBackend & gripper, const GripperSettings & settings,
  const std::shared_ptr<ResultRecord<ResultT>> & record)
{
  const std::size_t results_before = record->results().size();
  TaskT task(std::make_unique<FakeTaskContext<ResultT>>(record), request, gripper, settings);
  task.execute();
  task.finish();
  const auto results = record->results();
  EXPECT_EQ(results.size(), results_before + 1);
  return results.size() == results_before ? ResultT{} : results.back();
}

}  // namespace manipulation_skill_server::test
