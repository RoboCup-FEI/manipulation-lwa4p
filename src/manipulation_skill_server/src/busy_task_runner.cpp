#include "manipulation_skill_server/busy_task_runner.hpp"

#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <utility>

namespace manipulation_skill_server
{

namespace
{

BusyTaskRunner::Outcome make_outcome(std::uint8_t code, std::string message)
{
  BusyTaskRunner::Outcome outcome;
  outcome.code = code;
  outcome.message = std::move(message);
  return outcome;
}

}  // namespace

BusyTaskRunner::BusyTaskRunner()
: worker_([this]() {worker_loop();}) {}

BusyTaskRunner::~BusyTaskRunner()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  job_ready_.notify_one();
  worker_.join();
}

void BusyTaskRunner::submit(Job job)
{
  // Without this check a job without `run` would block the runner forever with busy_ set.
  if (!job.run || !job.deliver || !job.deliver_outcome) {
    throw std::invalid_argument("a job needs run, deliver and deliver_outcome");
  }

  std::optional<Outcome> refusal;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (faulted_) {
      refusal = make_outcome(
        Outcome::INTERNAL_ERROR,
        "the server stopped accepting goals after an internal error and must be restarted: " +
          fault_message_);
    } else if (busy_) {
      refusal = make_outcome(Outcome::BUSY, "another action is running");
    } else {
      // Reserved under the lock, before the worker wakes up, so a second submit sees it.
      busy_ = true;
      pending_job_ = std::move(job);
    }
  }

  if (refusal) {
    job.deliver_outcome(*refusal);
  } else {
    job_ready_.notify_one();
  }
}

void BusyTaskRunner::worker_loop()
{
  while (true) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      job_ready_.wait(lock, [this]() {return stopping_ || pending_job_.has_value();});
      if (!pending_job_) {
        return;
      }
      job = std::move(*pending_job_);
      pending_job_.reset();
    }

    std::string error;
    try {
      job.run();
    } catch (const std::exception & exception) {
      error = exception.what();
    } catch (...) {
      error = "unknown exception";
    }

    if (!error.empty()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        faulted_ = true;
        fault_message_ = error;
      }
      // busy_ stays true: nothing may run after a fault.
      job.deliver_outcome(make_outcome(Outcome::INTERNAL_ERROR, "internal error: " + error));
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
    }
    // Delivered after the worker is free: a caller that sends its next goal as soon as it
    // has this result must not get BUSY.
    job.deliver();
  }
}

}  // namespace manipulation_skill_server
