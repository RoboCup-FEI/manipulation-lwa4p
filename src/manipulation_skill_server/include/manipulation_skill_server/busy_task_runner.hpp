#pragma once

#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "manipulation_interfaces/msg/outcome.hpp"

namespace manipulation_skill_server
{

/// @brief Runs one job at a time on its own worker thread, without a queue.
///
/// A job submitted while another one runs ends at once with `BUSY` and never runs.
/// When a job throws, the runner is faulted for good: the robot may be in an unknown
/// state, so every later job ends with `INTERNAL_ERROR` until the process restarts.
/// Every job the runner receives gets exactly one result.
/// The worker is free before it delivers a result, so the caller may send its next goal
/// as soon as it has the result.
class BusyTaskRunner
{
public:
  using Outcome = manipulation_interfaces::msg::Outcome;

  /// @brief One goal for the runner; all three functions must be set.
  struct Job
  {
    /// Does the work and keeps its result for `deliver`; runs on the worker thread.
    /// Throws when it cannot tell what state the robot is in.
    std::function<void()> run;
    /// Delivers the result of `run`; must not throw.
    std::function<void()> deliver;
    /// Delivers a result that carries only this outcome, instead of `deliver`: for a refused
    /// job, and for a job whose `run` threw. Must not throw.
    std::function<void(const Outcome &)> deliver_outcome;
  };

  /// @brief Starts the worker thread.
  BusyTaskRunner();

  /// @brief Waits for the running job to return, then stops the worker thread.
  ///
  /// Cancel the running job first: the destructor does not interrupt it.
  ~BusyTaskRunner();

  BusyTaskRunner(const BusyTaskRunner &) = delete;
  BusyTaskRunner & operator=(const BusyTaskRunner &) = delete;

  /// @brief Hands a job to the worker and returns without waiting for it.
  ///
  /// A refused job gets its result on the calling thread before this returns.
  /// @throws std::invalid_argument if a function of `job` is not set.
  void submit(Job job);

private:
  void worker_loop();

  std::mutex mutex_;
  std::condition_variable job_ready_;
  std::optional<Job> pending_job_;
  bool busy_{false};
  bool stopping_{false};
  bool faulted_{false};
  std::string fault_message_;
  // Declared last: the worker starts only after the members it uses exist.
  std::thread worker_;
};

}  // namespace manipulation_skill_server
