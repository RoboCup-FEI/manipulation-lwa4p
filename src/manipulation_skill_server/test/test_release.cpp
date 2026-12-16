#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "fakes.hpp"
#include "manipulation_skill_server/release.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using Outcome = manipulation_interfaces::msg::Outcome;

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
constexpr double INF_VALUE = std::numeric_limits<double>::infinity();

class ReleaseTest : public ::testing::Test
{
protected:
  Release::Result run(double width_m)
  {
    Release::Goal goal;
    goal.width_m = width_m;
    return release(goal, gripper_, settings_, cancel_.check());
  }

  CancelFlag cancel_;
  FakeGripperBackend gripper_;
  GripperSettings settings_ = wsg_settings();
};

TEST_F(ReleaseTest, OpensToTheRequestedGap)
{
  gripper_.gap = 0.02;
  const Release::Result result = run(0.05);
  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.05);
}

TEST_F(ReleaseTest, ZeroOpensToTheOpenGap)
{
  gripper_.gap = 0.02;
  EXPECT_EQ(run(0.0).outcome.code, Outcome::SUCCESS);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.085);
}

TEST_F(ReleaseTest, NeverClosesTheFingersButEndsAGrip)
{
  gripper_.gap = 0.07;
  const Release::Result result = run(0.05);
  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  EXPECT_NE(result.outcome.message.find("already open"), std::string::npos);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.07);
}

TEST_F(ReleaseTest, FingersWithinToleranceStayWhereTheyAre)
{
  gripper_.gap = 0.0485;
  EXPECT_EQ(run(0.05).outcome.code, Outcome::SUCCESS);
  ASSERT_EQ(gripper_.opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_.opened_to_m[0], 0.0485);
}

TEST_F(ReleaseTest, AlreadyOpenFingersThatDoNotStopFail)
{
  gripper_.gap = 0.07;
  gripper_.open_result = {ExecutionStatus::Failed, "aborted"};
  const Release::Result result = run(0.05);
  EXPECT_EQ(result.outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_EQ(result.outcome.message, "aborted");
}

TEST_F(ReleaseTest, MapsEveryExecutionStatus)
{
  gripper_.gap = 0.0;
  gripper_.open_result = {ExecutionStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.05).outcome.code, Outcome::CANCELED);
  gripper_.open_result = {ExecutionStatus::Failed, "aborted"};
  const Release::Result failed = run(0.05);
  EXPECT_EQ(failed.outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_EQ(failed.outcome.message, "aborted");
}

TEST_F(ReleaseTest, RejectsInvalidWidths)
{
  for (const double width : {-0.01, 0.09, NAN_VALUE, INF_VALUE}) {
    EXPECT_EQ(run(width).outcome.code, Outcome::INVALID_GOAL) << width;
  }
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

TEST_F(ReleaseTest, UnknownGripperStateIsExecutionFailed)
{
  gripper_.gap.reset();
  EXPECT_EQ(run(0.05).outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

TEST_F(ReleaseTest, CancelBeforeMotionKeepsTheFingersStill)
{
  gripper_.gap = 0.0;
  cancel_.requested = true;
  EXPECT_EQ(run(0.05).outcome.code, Outcome::CANCELED);
  EXPECT_TRUE(gripper_.opened_to_m.empty());
}

}  // namespace
}  // namespace manipulation_skill_server::test
