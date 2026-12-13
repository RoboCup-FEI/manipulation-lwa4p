#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>

#include "fakes.hpp"
#include "manipulation_skill_server/release_task.hpp"

namespace manipulation_skill_server::test
{
namespace
{

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
constexpr double INF_VALUE = std::numeric_limits<double>::infinity();

class ReleaseTaskTest : public ::testing::Test
{
protected:
  ReleaseResult run(double width_m)
  {
    return run_task<ReleaseTask, ReleaseResult>(
      ReleaseRequest{width_m}, gripper_, settings_, record_);
  }

  std::shared_ptr<ResultRecord<ReleaseResult>> record_ =
    std::make_shared<ResultRecord<ReleaseResult>>();
  FakeGripperBackend gripper_;
  GripperSettings settings_ = wsg_settings();
};

TEST_F(ReleaseTaskTest, OpensToTheRequestedGap)
{
  gripper_.gap = 0.02;
  const ReleaseResult result = run(0.05);
  EXPECT_EQ(result.outcome.code, OutcomeCode::Success);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.05);
}

TEST_F(ReleaseTaskTest, ZeroOpensToTheOpenGap)
{
  gripper_.gap = 0.02;
  EXPECT_EQ(run(0.0).outcome.code, OutcomeCode::Success);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.085);
}

TEST_F(ReleaseTaskTest, NeverClosesTheFingersButEndsAGrip)
{
  gripper_.gap = 0.07;
  const ReleaseResult result = run(0.05);
  EXPECT_EQ(result.outcome.code, OutcomeCode::Success);
  EXPECT_NE(result.outcome.message.find("already open"), std::string::npos);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.07);
}

TEST_F(ReleaseTaskTest, FingersWithinToleranceStayWhereTheyAre)
{
  gripper_.gap = 0.0485;
  EXPECT_EQ(run(0.05).outcome.code, OutcomeCode::Success);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.0485);
}

TEST_F(ReleaseTaskTest, AlreadyOpenFingersThatDoNotStopFail)
{
  gripper_.gap = 0.07;
  gripper_.open_result = {ExecutionStatus::Failed, "aborted"};
  const ReleaseResult result = run(0.05);
  EXPECT_EQ(result.outcome.code, OutcomeCode::ExecutionFailed);
  EXPECT_EQ(result.outcome.message, "aborted");
}

TEST_F(ReleaseTaskTest, MapsEveryExecutionStatus)
{
  gripper_.gap = 0.0;
  gripper_.open_result = {ExecutionStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.05).outcome.code, OutcomeCode::Canceled);
  gripper_.open_result = {ExecutionStatus::Failed, "aborted"};
  const ReleaseResult failed = run(0.05);
  EXPECT_EQ(failed.outcome.code, OutcomeCode::ExecutionFailed);
  EXPECT_EQ(failed.outcome.message, "aborted");
}

TEST_F(ReleaseTaskTest, RejectsInvalidWidths)
{
  for (const double width : {-0.01, 0.09, NAN_VALUE, INF_VALUE}) {
    const ReleaseResult result = run(width);
    EXPECT_EQ(result.outcome.code, OutcomeCode::InvalidGoal) << width;
  }
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

TEST_F(ReleaseTaskTest, UnknownGripperStateIsExecutionFailed)
{
  gripper_.gap.reset();
  EXPECT_EQ(run(0.05).outcome.code, OutcomeCode::ExecutionFailed);
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

TEST_F(ReleaseTaskTest, CancelBeforeMotionKeepsTheFingersStill)
{
  gripper_.gap = 0.0;
  record_->request_cancel();
  EXPECT_EQ(run(0.05).outcome.code, OutcomeCode::Canceled);
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

}  // namespace
}  // namespace manipulation_skill_server::test
