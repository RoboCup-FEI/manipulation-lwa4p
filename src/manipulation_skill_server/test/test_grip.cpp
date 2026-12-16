#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>

#include "fakes.hpp"
#include "manipulation_skill_server/grip.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using Outcome = manipulation_interfaces::msg::Outcome;

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
constexpr double INF_VALUE = std::numeric_limits<double>::infinity();

class GripTest : public ::testing::Test
{
protected:
  Grip::Result run(double width_m, double max_force_n = 0.0)
  {
    Grip::Goal goal;
    goal.width_m = width_m;
    goal.max_force_n = max_force_n;
    return grip(goal, gripper_, settings_, cancel_.check());
  }

  /// Expects INVALID_GOAL whose message contains `reason`, with no gripper motion.
  void expect_invalid(double width_m, double max_force_n, const std::string & reason)
  {
    const Grip::Result result = run(width_m, max_force_n);
    EXPECT_EQ(result.outcome.code, Outcome::INVALID_GOAL);
    EXPECT_NE(result.outcome.message.find(reason), std::string::npos) << result.outcome.message;
    EXPECT_EQ(gripper_.close_calls, 0);
  }

  CancelFlag cancel_;
  FakeGripperBackend gripper_;
  GripperSettings settings_ = wsg_settings();
};

TEST_F(GripTest, HoldingIsSuccessWithTheDefaultForce)
{
  gripper_.gap = 0.06;
  const Grip::Result result = run(0.03);
  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  EXPECT_EQ(result.outcome.message, "holding");
  EXPECT_EQ(gripper_.close_calls, 1);
  EXPECT_DOUBLE_EQ(gripper_.closed_width_m, 0.03);
  EXPECT_DOUBLE_EQ(gripper_.closed_force_n, 35.0);
}

TEST_F(GripTest, PassesTheRequestedForce)
{
  EXPECT_EQ(run(0.03, 20.0).outcome.code, Outcome::SUCCESS);
  EXPECT_DOUBLE_EQ(gripper_.closed_force_n, 20.0);
}

TEST_F(GripTest, ForceAtTheRangeLimitsIsValid)
{
  EXPECT_EQ(run(0.03, 5.0).outcome.code, Outcome::SUCCESS);
  EXPECT_EQ(run(0.03, 80.0).outcome.code, Outcome::SUCCESS);
}

TEST_F(GripTest, MapsEveryClosingStatus)
{
  gripper_.grip_result = {ClosingStatus::Empty, "closed on nothing"};
  EXPECT_EQ(run(0.03).outcome.code, Outcome::GRIP_FAILED);
  gripper_.grip_result = {ClosingStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.03).outcome.code, Outcome::CANCELED);
  gripper_.grip_result = {ClosingStatus::Failed, "timeout"};
  const Grip::Result failed = run(0.03);
  EXPECT_EQ(failed.outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_EQ(failed.outcome.message, "timeout");
}

TEST_F(GripTest, RejectsInvalidWidths)
{
  expect_invalid(0.0, 0.0, "width_m");
  expect_invalid(-0.01, 0.0, "width_m");
  expect_invalid(0.09, 0.0, "width_m");
  expect_invalid(NAN_VALUE, 0.0, "width_m");
  expect_invalid(INF_VALUE, 0.0, "width_m");
}

TEST_F(GripTest, RejectsForcesOutsideTheRange)
{
  expect_invalid(0.03, 4.9, "max_force_n");
  expect_invalid(0.03, 81.0, "max_force_n");
  expect_invalid(0.03, -10.0, "max_force_n");
  expect_invalid(0.03, NAN_VALUE, "max_force_n");
  expect_invalid(0.03, INF_VALUE, "max_force_n");
}

TEST_F(GripTest, FingersNarrowerThanTheObjectDoNotMove)
{
  gripper_.gap = 0.02;
  const Grip::Result result = run(0.03);
  EXPECT_EQ(result.outcome.code, Outcome::GRIP_FAILED);
  EXPECT_NE(result.outcome.message.find("Release"), std::string::npos);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTest, FingersWithinToleranceOfTheObjectWidthClose)
{
  gripper_.gap = 0.0285;
  EXPECT_EQ(run(0.03).outcome.code, Outcome::SUCCESS);
  EXPECT_EQ(gripper_.close_calls, 1);
}

TEST_F(GripTest, UnknownGripperStateIsExecutionFailed)
{
  gripper_.gap.reset();
  EXPECT_EQ(run(0.03).outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTest, CancelBeforeMotionKeepsTheFingersStill)
{
  cancel_.requested = true;
  EXPECT_EQ(run(0.03).outcome.code, Outcome::CANCELED);
  EXPECT_EQ(gripper_.close_calls, 0);
}

TEST_F(GripTest, PassesTheCancelCheckToTheBackend)
{
  bool saw_cancel = false;
  gripper_.during_motion = [this, &saw_cancel](const CancelCheck & canceled) {
      cancel_.requested = true;
      saw_cancel = canceled();
    };
  gripper_.grip_result = {ClosingStatus::Canceled, "stopped"};
  EXPECT_EQ(run(0.03).outcome.code, Outcome::CANCELED);
  EXPECT_TRUE(saw_cancel);
}

TEST_F(GripTest, BackendExceptionsPassThrough)
{
  gripper_.during_motion = [](const CancelCheck &) {
      throw std::runtime_error("fingers state unknown");
    };
  EXPECT_THROW(run(0.03), std::runtime_error);
}

}  // namespace
}  // namespace manipulation_skill_server::test
