#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "fakes.hpp"
#include "manipulation_skill_server/grip_task.hpp"

namespace manipulation_skill_server::test
{
namespace
{

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
constexpr double INF_VALUE = std::numeric_limits<double>::infinity();

class GripTaskTest : public ::testing::Test
{
protected:
  GripResult run(double width_m, double max_force_n = 0.0)
  {
    return run_task<GripTask, GripResult>(
      GripRequest{width_m, max_force_n}, gripper_, settings_, record_);
  }

  /// Expects INVALID_GOAL whose message contains `reason`, with no gripper motion.
  void expect_invalid(double width_m, double max_force_n, const std::string & reason)
  {
    const GripResult result = run(width_m, max_force_n);
    EXPECT_EQ(result.outcome.code, OutcomeCode::InvalidGoal);
    EXPECT_NE(result.outcome.message.find(reason), std::string::npos) << result.outcome.message;
    EXPECT_EQ(gripper_.close_calls, 0);
  }

  std::shared_ptr<ResultRecord<GripResult>> record_ = std::make_shared<ResultRecord<GripResult>>();
  FakeGripperBackend gripper_;
  GripperSettings settings_ = wsg_settings();
};

TEST_F(GripTaskTest, HoldingIsSuccessWithTheDefaultForce)
{
  gripper_.gap = 0.06;
  const GripResult result = run(0.03);
  EXPECT_EQ(result.outcome.code, OutcomeCode::Success);
  EXPECT_EQ(result.outcome.message, "holding");
  EXPECT_EQ(gripper_.close_calls, 1);
  EXPECT_DOUBLE_EQ(gripper_.closed_width_m, 0.03);
  EXPECT_DOUBLE_EQ(gripper_.closed_force_n, 35.0);
}

TEST_F(GripTaskTest, PassesTheRequestedForce)
{
  EXPECT_EQ(run(0.03, 20.0).outcome.code, OutcomeCode::Success);
  EXPECT_DOUBLE_EQ(gripper_.closed_force_n, 20.0);
}

TEST_F(GripTaskTest, ForceAtTheRangeLimitsIsValid)
{
  EXPECT_EQ(run(0.03, 5.0).outcome.code, OutcomeCode::Success);
  EXPECT_EQ(run(0.03, 80.0).outcome.code, OutcomeCode::Success);
}

TEST_F(GripTaskTest, MapsEveryClosingStatus)
{
  gripper_.grip_result = {ClosingStatus::Empty, "closed on nothing"};
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::GripFailed);
  gripper_.grip_result = {ClosingStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::Canceled);
  gripper_.grip_result = {ClosingStatus::Failed, "timeout"};
  const GripResult failed = run(0.03);
  EXPECT_EQ(failed.outcome.code, OutcomeCode::ExecutionFailed);
  EXPECT_EQ(failed.outcome.message, "timeout");
}

TEST_F(GripTaskTest, RejectsInvalidWidths)
{
  expect_invalid(0.0, 0.0, "width_m");
  expect_invalid(-0.01, 0.0, "width_m");
  expect_invalid(0.09, 0.0, "width_m");
  expect_invalid(NAN_VALUE, 0.0, "width_m");
  expect_invalid(INF_VALUE, 0.0, "width_m");
}

TEST_F(GripTaskTest, RejectsForcesOutsideTheRange)
{
  expect_invalid(0.03, 4.9, "max_force_n");
  expect_invalid(0.03, 81.0, "max_force_n");
  expect_invalid(0.03, -10.0, "max_force_n");
  expect_invalid(0.03, NAN_VALUE, "max_force_n");
  expect_invalid(0.03, INF_VALUE, "max_force_n");
}

TEST_F(GripTaskTest, FingersNarrowerThanTheObjectDoNotMove)
{
  gripper_.gap = 0.02;
  const GripResult result = run(0.03);
  EXPECT_EQ(result.outcome.code, OutcomeCode::GripFailed);
  EXPECT_NE(result.outcome.message.find("Release"), std::string::npos);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTaskTest, FingersWithinToleranceOfTheObjectWidthClose)
{
  gripper_.gap = 0.0285;
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::Success);
  EXPECT_EQ(gripper_.close_calls, 1);
}

TEST_F(GripTaskTest, UnknownGripperStateIsExecutionFailed)
{
  gripper_.gap.reset();
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::ExecutionFailed);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTaskTest, CancelBeforeMotionKeepsTheFingersStill)
{
  record_->request_cancel();
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::Canceled);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTaskTest, PassesTheCancellationToTheBackend)
{
  bool saw_cancel = false;
  gripper_.during_motion = [this, &saw_cancel](const CancellationToken & cancellation) {
      record_->request_cancel();
      saw_cancel = cancellation.cancel_requested();
    };
  gripper_.grip_result = {ClosingStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.03).outcome.code, OutcomeCode::Canceled);
  EXPECT_TRUE(saw_cancel);
}

TEST_F(GripTaskTest, BackendExceptionsPassThrough)
{
  gripper_.during_motion = [](const CancellationToken &) {
      throw std::runtime_error("fingers state unknown");
    };
  GripTask task(
    std::make_unique<FakeTaskContext<GripResult>>(record_), GripRequest{0.03, 0.0}, gripper_,
    settings_);
  EXPECT_THROW(task.execute(), std::runtime_error);
}

}  // namespace
}  // namespace manipulation_skill_server::test
