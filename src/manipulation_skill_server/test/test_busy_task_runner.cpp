#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "manipulation_skill_server/busy_task_runner.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using Job = BusyTaskRunner::Job;
using Outcome = BusyTaskRunner::Outcome;

/// The outcomes one caller receives, from any thread.
class Record
{
public:
  void add(const Outcome & outcome)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      outcomes_.push_back(outcome);
    }
    changed_.notify_all();
    if (on_result) {
      on_result();
    }
  }

  /// Runs on the delivering thread after each result, as a caller reacting to it would.
  std::function<void()> on_result;

  bool wait_for_one()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(
      lock, std::chrono::seconds(5), [this]() {return !outcomes_.empty();});
  }

  std::vector<Outcome> outcomes() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return outcomes_;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::vector<Outcome> outcomes_;
};

Outcome make_outcome(std::uint8_t code, const std::string & message)
{
  Outcome outcome;
  outcome.code = code;
  outcome.message = message;
  return outcome;
}

/// A job whose `run` calls `work`, delivering SUCCESS into `record`.
Job make_job(const std::shared_ptr<Record> & record, std::function<void()> work = [] {})
{
  return {
    work, [record]() {record->add(make_outcome(Outcome::SUCCESS, "done"));},
    [record](const Outcome & outcome) {record->add(outcome);}};
}

/// A job that tells when it started and waits for the test to open the gate.
Job gated_job(
  const std::shared_ptr<Record> & record, std::shared_future<void> gate,
  std::promise<void> * started = nullptr)
{
  return make_job(record, [gate, started]() {
             if (started != nullptr) {
               started->set_value();
             }
             gate.wait();
  });
}

TEST(BusyTaskRunner, RunsAcceptedJobAndDeliversItsResult)
{
  BusyTaskRunner runner;
  auto record = std::make_shared<Record>();

  runner.submit(make_job(record));

  ASSERT_TRUE(record->wait_for_one());
  ASSERT_EQ(record->outcomes().size(), 1u);
  EXPECT_EQ(record->outcomes()[0].code, Outcome::SUCCESS);
}

TEST(BusyTaskRunner, RefusesJobWithBusyWhileAnotherRuns)
{
  BusyTaskRunner runner;
  std::promise<void> gate;
  std::promise<void> started;
  auto running = std::make_shared<Record>();
  auto refused = std::make_shared<Record>();

  runner.submit(gated_job(running, gate.get_future().share(), &started));
  started.get_future().wait();

  runner.submit(make_job(refused));

  ASSERT_EQ(refused->outcomes().size(), 1u);  // delivered before submit() returned
  EXPECT_EQ(refused->outcomes()[0].code, Outcome::BUSY);
  EXPECT_TRUE(running->outcomes().empty());

  gate.set_value();
  ASSERT_TRUE(running->wait_for_one());
  EXPECT_EQ(running->outcomes()[0].code, Outcome::SUCCESS);
  EXPECT_EQ(refused->outcomes().size(), 1u);
}

TEST(BusyTaskRunner, RefusesJobWithBusyBeforeWorkerPicksUpAcceptedOne)
{
  // The worker may still be waiting for its first job: submit() must reserve it itself.
  BusyTaskRunner runner;
  std::promise<void> gate;
  auto running = std::make_shared<Record>();
  auto refused = std::make_shared<Record>();

  runner.submit(gated_job(running, gate.get_future().share()));
  runner.submit(make_job(refused));

  ASSERT_EQ(refused->outcomes().size(), 1u);
  EXPECT_EQ(refused->outcomes()[0].code, Outcome::BUSY);
  gate.set_value();
  ASSERT_TRUE(running->wait_for_one());
}

TEST(BusyTaskRunner, WorkerIsFreeWhenCallerGetsResult)
{
  // The caller sends its next goal from inside the delivery of the previous result.
  BusyTaskRunner runner;
  auto first = std::make_shared<Record>();
  auto second = std::make_shared<Record>();
  first->on_result = [&runner, second]() {runner.submit(make_job(second));};

  runner.submit(make_job(first));

  ASSERT_TRUE(second->wait_for_one());
  EXPECT_EQ(second->outcomes()[0].code, Outcome::SUCCESS);
}

TEST(BusyTaskRunner, ThrowingJobEndsWithInternalErrorAndFaultsRunner)
{
  BusyTaskRunner runner;
  auto failing = std::make_shared<Record>();
  auto later = std::make_shared<Record>();

  runner.submit(make_job(failing, []() {throw std::runtime_error("arm state unknown");}));
  ASSERT_TRUE(failing->wait_for_one());
  ASSERT_EQ(failing->outcomes().size(), 1u);
  EXPECT_EQ(failing->outcomes()[0].code, Outcome::INTERNAL_ERROR);
  EXPECT_NE(failing->outcomes()[0].message.find("arm state unknown"), std::string::npos);

  // The fault is recorded before the failing job's result is delivered.
  runner.submit(make_job(later));

  ASSERT_EQ(later->outcomes().size(), 1u);
  EXPECT_EQ(later->outcomes()[0].code, Outcome::INTERNAL_ERROR);
  EXPECT_NE(later->outcomes()[0].message.find("arm state unknown"), std::string::npos);
}

TEST(BusyTaskRunner, RejectsIncompleteJob)
{
  BusyTaskRunner runner;
  auto record = std::make_shared<Record>();
  Job job = make_job(record);
  job.deliver = nullptr;
  EXPECT_THROW(runner.submit(job), std::invalid_argument);
  EXPECT_THROW(runner.submit(Job{}), std::invalid_argument);
}

TEST(BusyTaskRunner, DestructorWaitsForRunningJob)
{
  std::promise<void> gate;
  std::promise<void> started;
  auto record = std::make_shared<Record>();
  std::future<void> destroyed;
  {
    auto runner = std::make_unique<BusyTaskRunner>();
    runner->submit(gated_job(record, gate.get_future().share(), &started));
    started.get_future().wait();
    destroyed = std::async(std::launch::async, [&runner]() {runner.reset();});

    EXPECT_EQ(destroyed.wait_for(std::chrono::milliseconds(100)), std::future_status::timeout);
    gate.set_value();
    destroyed.wait();
  }
  ASSERT_EQ(record->outcomes().size(), 1u);
  EXPECT_EQ(record->outcomes()[0].code, Outcome::SUCCESS);
}

}  // namespace
}  // namespace manipulation_skill_server::test
