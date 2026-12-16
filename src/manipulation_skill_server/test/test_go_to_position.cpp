#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "fakes.hpp"
#include "manipulation_skill_server/go_to_position.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using Goal = GoToPosition::Goal;
using Result = GoToPosition::Result;
using Outcome = manipulation_interfaces::msg::Outcome;

constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
constexpr double INF_VALUE = std::numeric_limits<double>::infinity();

TcpCandidate make_candidate(const std::string & id, double quality = NAN_VALUE)
{
  TcpCandidate candidate;
  candidate.id = id;
  candidate.tcp_pose.header.frame_id = "arm_base_link";
  candidate.tcp_pose.pose.position.x = 0.3;
  candidate.tcp_pose.pose.position.z = 0.2;
  candidate.quality = quality;
  return candidate;
}

Goal candidates_goal(std::vector<TcpCandidate> candidates)
{
  Goal goal;
  goal.candidates = std::move(candidates);
  return goal;
}

Goal named_goal(const std::string & name)
{
  Goal goal;
  goal.named_target = name;
  return goal;
}

class GoToPositionTest : public ::testing::Test
{
protected:
  GoToPositionTest()
  {
    named_poses_ = {{"home", {{"arm_joint_1", 0.0}, {"arm_joint_2", 0.5}}}};
    settings_.planning_budget = std::chrono::duration<double>(2.0);
  }

  Result run(Goal goal)
  {
    return go_to_position(std::move(goal), backend_, named_poses_, settings_, cancel_.check());
  }

  /// Expects INVALID_GOAL whose message contains `reason`, with no backend call.
  void expect_invalid(Goal goal, const std::string & reason)
  {
    const Result result = run(std::move(goal));
    EXPECT_EQ(result.outcome.code, Outcome::INVALID_GOAL);
    EXPECT_NE(result.outcome.message.find(reason), std::string::npos) << result.outcome.message;
    EXPECT_TRUE(result.selected_candidate_id.empty());
    EXPECT_EQ(backend_.plan_calls, 0);
    EXPECT_TRUE(backend_.executed_ids.empty());
  }

  CancelFlag cancel_;
  FakeMotionBackend backend_;
  NamedPoses named_poses_;
  GoToPositionSettings settings_;
};

// Goal validation.

TEST_F(GoToPositionTest, RejectsGoalWithNeitherCandidatesNorNamedTarget)
{
  expect_invalid(Goal{}, "exactly one");
}

TEST_F(GoToPositionTest, RejectsGoalWithBothCandidatesAndNamedTarget)
{
  Goal goal = candidates_goal({make_candidate("a")});
  goal.named_target = "home";
  expect_invalid(goal, "exactly one");
}

TEST_F(GoToPositionTest, RejectsUnknownProfile)
{
  Goal goal = candidates_goal({make_candidate("a")});
  goal.profile = 7;
  expect_invalid(goal, "unknown profile 7");
}

TEST_F(GoToPositionTest, RejectsNamedTargetWithLin)
{
  Goal goal = named_goal("home");
  goal.profile = Goal::LIN;
  expect_invalid(goal, "only the PTP profile");
}

TEST_F(GoToPositionTest, RejectsUnknownNamedTarget)
{
  expect_invalid(named_goal("nowhere"), "unknown named target 'nowhere'");
}

TEST_F(GoToPositionTest, RejectsCandidateWithEmptyId)
{
  expect_invalid(candidates_goal({make_candidate("a"), make_candidate("")}), "candidate 1");
}

TEST_F(GoToPositionTest, RejectsDuplicateCandidateIds)
{
  expect_invalid(
    candidates_goal({make_candidate("a"), make_candidate("b"), make_candidate("a")}),
    "'a' is not unique");
}

TEST_F(GoToPositionTest, RejectsCandidateWithEmptyFrame)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.header.frame_id.clear();
  expect_invalid(candidates_goal({candidate}), "empty frame_id");
}

TEST_F(GoToPositionTest, RejectsCandidateWithNegativeStamp)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.header.stamp.sec = -1;
  expect_invalid(candidates_goal({candidate}), "negative stamp");
}

TEST_F(GoToPositionTest, RejectsCandidateWithNonFinitePosition)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.pose.position.y = NAN_VALUE;
  expect_invalid(candidates_goal({candidate}), "non-finite position");
}

TEST_F(GoToPositionTest, RejectsZeroQuaternionPlaceholder)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.pose.orientation.w = 0.0;
  expect_invalid(candidates_goal({candidate}), "not a unit quaternion");
}

TEST_F(GoToPositionTest, RejectsNonUnitQuaternion)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.pose.orientation.w = 1.01;
  expect_invalid(candidates_goal({candidate}), "not a unit quaternion");
}

TEST_F(GoToPositionTest, RejectsInfiniteQuality)
{
  expect_invalid(candidates_goal({make_candidate("a", INF_VALUE)}), "infinite quality");
}

TEST_F(GoToPositionTest, AcceptsAlmostUnitQuaternionAndPassesItNormalized)
{
  TcpCandidate candidate = make_candidate("a");
  candidate.tcp_pose.pose.orientation.w = 1.0005;
  backend_.candidate_costs = {{"a", 1.0}};

  const Result result = run(candidates_goal({candidate}));

  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  ASSERT_EQ(backend_.planned_candidates.size(), 1u);
  EXPECT_DOUBLE_EQ(backend_.planned_candidates[0].tcp_pose.pose.orientation.w, 1.0);
}

// Named target.

TEST_F(GoToPositionTest, MovesToNamedTarget)
{
  const Result result = run(named_goal("home"));

  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  EXPECT_TRUE(result.selected_candidate_id.empty());
  const JointTarget expected{{"arm_joint_1", 0.0}, {"arm_joint_2", 0.5}};
  EXPECT_EQ(backend_.planned_joints, expected);
  EXPECT_DOUBLE_EQ(backend_.planned_budget.count(), 2.0);
  EXPECT_EQ(backend_.executed_ids.size(), 1u);
}

TEST_F(GoToPositionTest, NamedTargetWithoutPlanEndsWithPlanningFailed)
{
  backend_.joint_plan_cost.reset();
  backend_.planning_message = "goal state in collision";

  const Result result = run(named_goal("home"));

  EXPECT_EQ(result.outcome.code, Outcome::PLANNING_FAILED);
  EXPECT_EQ(result.outcome.message, "goal state in collision");
  EXPECT_TRUE(backend_.executed_ids.empty());
}

// Candidates.

TEST_F(GoToPositionTest, PassesCandidatesProfileAndBudgetToBackend)
{
  backend_.candidate_costs = {{"a", 1.0}};
  Goal goal = candidates_goal({make_candidate("a"), make_candidate("b")});
  goal.profile = Goal::LIN;

  run(goal);

  ASSERT_EQ(backend_.planned_candidates.size(), 2u);
  EXPECT_EQ(backend_.planned_candidates[1].id, "b");
  EXPECT_EQ(backend_.planned_profile, Goal::LIN);
  EXPECT_DOUBLE_EQ(backend_.planned_budget.count(), 2.0);
}

TEST_F(GoToPositionTest, MovesToCheapestPlanNotFirstFeasible)
{
  backend_.candidate_costs = {{"a", 3.0}, {"b", 1.0}, {"c", 2.0}};

  const Result result =
    run(candidates_goal({make_candidate("a"), make_candidate("b"), make_candidate("c")}));

  EXPECT_EQ(result.outcome.code, Outcome::SUCCESS);
  EXPECT_EQ(result.selected_candidate_id, "b");
  EXPECT_EQ(backend_.executed_ids, std::vector<std::string>{"b"});
}

TEST_F(GoToPositionTest, QualityCanOutweighMotionCost)
{
  // Selection costs with weights 1 and 1: a = 1 - 0 = 1, b = 1.5 - 1 = 0.5.
  backend_.candidate_costs = {{"a", 1.0}, {"b", 1.5}};

  const Result result = run(candidates_goal({make_candidate("a", 0.0), make_candidate("b", 1.0)}));

  EXPECT_EQ(result.selected_candidate_id, "b");
}

TEST_F(GoToPositionTest, NanQualityIsNoEstimateAndRankedAsZero)
{
  // a has no estimate (NaN, ranked as 0), b has a negative one.
  backend_.candidate_costs = {{"b", 1.0}, {"a", 1.0}};

  const Result result =
    run(candidates_goal({make_candidate("a", NAN_VALUE), make_candidate("b", -0.5)}));

  EXPECT_EQ(result.selected_candidate_id, "a");
}

TEST_F(GoToPositionTest, ZeroQualityWeightRanksByMotionCostOnly)
{
  settings_.quality_weight = 0.0;
  backend_.candidate_costs = {{"a", 1.0}, {"b", 1.5}};

  const Result result =
    run(candidates_goal({make_candidate("a", 0.0), make_candidate("b", 100.0)}));

  EXPECT_EQ(result.selected_candidate_id, "a");
}

TEST_F(GoToPositionTest, EqualCostsKeepBackendOrder)
{
  backend_.candidate_costs = {{"c", 1.0}, {"a", 1.0}};

  const Result result = run(candidates_goal({make_candidate("a"), make_candidate("c")}));

  EXPECT_EQ(result.selected_candidate_id, "c");
}

TEST_F(GoToPositionTest, NoFeasibleCandidateEndsWithPlanningFailed)
{
  backend_.planning_message = "no IK solution for a, b";

  const Result result = run(candidates_goal({make_candidate("a"), make_candidate("b")}));

  EXPECT_EQ(result.outcome.code, Outcome::PLANNING_FAILED);
  EXPECT_EQ(result.outcome.message, "no IK solution for a, b");
  EXPECT_TRUE(result.selected_candidate_id.empty());
  EXPECT_TRUE(backend_.executed_ids.empty());
}

TEST_F(GoToPositionTest, PlanningFailedHasMessageEvenWithoutBackendReason)
{
  const Result result = run(candidates_goal({make_candidate("a")}));

  EXPECT_EQ(result.outcome.code, Outcome::PLANNING_FAILED);
  EXPECT_FALSE(result.outcome.message.empty());
}

// Cancellation and execution.

TEST_F(GoToPositionTest, CancelDuringPlanningEndsWithCanceledWithoutMotion)
{
  backend_.candidate_costs = {{"a", 1.0}};
  backend_.during_planning = [this]() {cancel_.requested = true;};

  const Result result = run(candidates_goal({make_candidate("a")}));

  EXPECT_EQ(result.outcome.code, Outcome::CANCELED);
  EXPECT_TRUE(result.selected_candidate_id.empty());
  EXPECT_TRUE(backend_.executed_ids.empty());
}

TEST_F(GoToPositionTest, CanceledExecutionEndsWithCanceledAndReportsCandidate)
{
  backend_.candidate_costs = {{"a", 1.0}};
  backend_.execution_result = {ExecutionStatus::Canceled, "stopped on request"};

  const Result result = run(candidates_goal({make_candidate("a")}));

  EXPECT_EQ(result.outcome.code, Outcome::CANCELED);
  EXPECT_EQ(result.outcome.message, "stopped on request");
  EXPECT_EQ(result.selected_candidate_id, "a");
}

TEST_F(GoToPositionTest, FailedExecutionEndsWithExecutionFailedWithoutRetry)
{
  backend_.candidate_costs = {{"a", 1.0}, {"b", 2.0}};
  backend_.execution_result = {ExecutionStatus::Failed, "controller aborted"};

  const Result result = run(candidates_goal({make_candidate("a"), make_candidate("b")}));

  EXPECT_EQ(result.outcome.code, Outcome::EXECUTION_FAILED);
  EXPECT_EQ(result.outcome.message, "controller aborted");
  EXPECT_EQ(result.selected_candidate_id, "a");
  EXPECT_EQ(backend_.executed_ids, std::vector<std::string>{"a"});
}

// Backend errors propagate, so the runner reports INTERNAL_ERROR and faults.

TEST_F(GoToPositionTest, BackendExceptionPropagates)
{
  backend_.candidate_costs = {{"a", 1.0}};
  backend_.during_execution = [](const CancelCheck &) {
      throw std::runtime_error("arm state unknown");
    };

  EXPECT_THROW(run(candidates_goal({make_candidate("a")})), std::runtime_error);
}

TEST_F(GoToPositionTest, PlanForUnknownCandidateIsLogicError)
{
  backend_.candidate_costs = {{"zzz", 1.0}};

  EXPECT_THROW(run(candidates_goal({make_candidate("a")})), std::logic_error);
  EXPECT_TRUE(backend_.executed_ids.empty());
}

TEST_F(GoToPositionTest, NonFiniteMotionCostIsLogicError)
{
  backend_.candidate_costs = {{"a", NAN_VALUE}};

  EXPECT_THROW(run(candidates_goal({make_candidate("a")})), std::logic_error);
  EXPECT_TRUE(backend_.executed_ids.empty());
}

// Settings.

TEST(GoToPositionSettings, RejectsInvalidValues)
{
  const auto settings = [](double budget_s, double motion_cost_weight, double quality_weight) {
      GoToPositionSettings s;
      s.planning_budget = std::chrono::duration<double>(budget_s);
      s.motion_cost_weight = motion_cost_weight;
      s.quality_weight = quality_weight;
      return s;
    };
  EXPECT_THROW(settings(0.0, 1.0, 1.0).validate(), std::invalid_argument);
  EXPECT_THROW(settings(INF_VALUE, 1.0, 1.0).validate(), std::invalid_argument);
  EXPECT_THROW(settings(1.0, -1.0, 1.0).validate(), std::invalid_argument);
  EXPECT_THROW(settings(1.0, 1.0, NAN_VALUE).validate(), std::invalid_argument);
  EXPECT_NO_THROW(settings(1.0, 0.0, 0.0).validate());
}

TEST(GoToPositionSettings, DefaultsWeighBothTermsEquallyWithinFiveSeconds)
{
  const GoToPositionSettings settings;
  EXPECT_DOUBLE_EQ(settings.planning_budget.count(), 5.0);
  EXPECT_DOUBLE_EQ(settings.motion_cost_weight, 1.0);
  EXPECT_DOUBLE_EQ(settings.quality_weight, 1.0);
  EXPECT_NO_THROW(settings.validate());
}

}  // namespace
}  // namespace manipulation_skill_server::test
