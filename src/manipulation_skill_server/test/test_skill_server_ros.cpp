#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fakes.hpp"
#include "manipulation_skill_server/skill_server_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using GoToPosition = manipulation_interfaces::action::GoToPosition;
using Grip = manipulation_interfaces::action::Grip;
using Release = manipulation_interfaces::action::Release;
using ClientGoalHandle = rclcpp_action::ClientGoalHandle<GoToPosition>;
using OutcomeMsg = manipulation_interfaces::msg::Outcome;

constexpr std::chrono::seconds TIMEOUT{10};

template<typename ActionT>
struct Finished
{
  rclcpp_action::ResultCode status{rclcpp_action::ResultCode::UNKNOWN};
  typename ActionT::Result result;
};
using FinishedGoal = Finished<GoToPosition>;

/// The parameters without a default.
std::vector<rclcpp::Parameter> gripper_parameters()
{
  return {
    rclcpp::Parameter("gripper.max_gap_m", 0.0895),
    rclcpp::Parameter("gripper.open_gap_m", 0.085),
    rclcpp::Parameter("gripper.force_range_n", std::vector<double>{5.0, 80.0}),
    rclcpp::Parameter("gripper.default_force_n", 35.0),
  };
}

std::vector<rclcpp::Parameter> test_parameters()
{
  auto parameters = gripper_parameters();
  parameters.insert(
    parameters.end(),
      {
        rclcpp::Parameter("named_poses.names", std::vector<std::string>{"home"}),
        rclcpp::Parameter("named_poses.joint_names",
          std::vector<std::string>{"joint_a", "joint_b"}),
        rclcpp::Parameter("named_poses.home", std::vector<double>{0.0, 0.5}),
        rclcpp::Parameter("go_to_position.planning_budget_s", 1.5),
        rclcpp::Parameter("go_to_position.selection_weights.motion_cost", 1.0),
        rclcpp::Parameter("go_to_position.selection_weights.quality", 0.0),
        rclcpp::Parameter("gripper.gap_tolerance_m", 0.001),
    });
  return parameters;
}

GoToPosition::Goal named_goal(const std::string & name)
{
  GoToPosition::Goal goal;
  goal.named_target = name;
  return goal;
}

manipulation_interfaces::msg::TcpCandidate candidate_msg(const std::string & id, double quality)
{
  manipulation_interfaces::msg::TcpCandidate msg;
  msg.id = id;
  msg.tcp_pose.header.frame_id = "arm_base_link";
  msg.tcp_pose.pose.position.x = 0.4;
  msg.tcp_pose.pose.orientation.w = 1.0;
  msg.quality = quality;
  return msg;
}

/// A server node and a client node in one executor, on a namespace of this test only.
class SkillServerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}

  static void TearDownTestSuite() {rclcpp::shutdown();}

  void TearDown() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    server_.reset();
  }

  /// A node options object for the server node.
  static rclcpp::NodeOptions options_with(
    std::vector<rclcpp::Parameter> parameters, bool declare_overrides = false)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(std::move(parameters));
    options.automatically_declare_parameters_from_overrides(declare_overrides);
    return options;
  }

  rclcpp::Node::SharedPtr make_node(
    const std::string & name, const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  {
    static int counter = 0;
    if (namespace_.empty()) {
      namespace_ =
        "/skill_server_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++);
    }
    return std::make_shared<rclcpp::Node>(name, namespace_, options);
  }

  /// Starts the server with a fake backend and a client, and waits for the action server.
  void start(const rclcpp::NodeOptions & options = options_with(test_parameters()))
  {
    auto server_node = make_node("skill_server", options);
    auto backend = std::make_unique<FakeMotionBackend>();
    backend_ = backend.get();
    auto gripper = std::make_unique<FakeGripperBackend>();
    gripper_ = gripper.get();
    server_ = std::make_unique<SkillServer>(server_node, std::move(backend), std::move(gripper));

    auto client_node = make_node("client");
    client_ = rclcpp_action::create_client<GoToPosition>(client_node, "go_to_position");
    grip_client_ = rclcpp_action::create_client<Grip>(client_node, "grip");
    release_client_ = rclcpp_action::create_client<Release>(client_node, "release");

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(server_node);
    executor_->add_node(client_node);
    spin_thread_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(client_->wait_for_action_server(TIMEOUT));
    ASSERT_TRUE(grip_client_->wait_for_action_server(TIMEOUT));
    ASSERT_TRUE(release_client_->wait_for_action_server(TIMEOUT));
  }

  template<typename ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr send_with(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal)
  {
    auto future = client->async_send_goal(goal);
    EXPECT_EQ(future.wait_for(TIMEOUT), std::future_status::ready);
    auto handle = future.get();
    EXPECT_NE(handle, nullptr) << "the goal was rejected";
    return handle;
  }

  template<typename ActionT>
  Finished<ActionT> wait_with(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle)
  {
    auto future = client->async_get_result(handle);
    EXPECT_EQ(future.wait_for(TIMEOUT), std::future_status::ready);
    const auto wrapped = future.get();
    return {wrapped.code, *wrapped.result};
  }

  ClientGoalHandle::SharedPtr send(const GoToPosition::Goal & goal)
  {
    return send_with<GoToPosition>(client_, goal);
  }

  FinishedGoal wait_for_result(const ClientGoalHandle::SharedPtr & handle)
  {
    return wait_with<GoToPosition>(client_, handle);
  }

  FinishedGoal send_and_wait(const GoToPosition::Goal & goal)
  {
    return wait_for_result(send(goal));
  }

  Finished<Grip> grip(double width_m, double max_force_n = 0.0)
  {
    Grip::Goal goal;
    goal.width_m = width_m;
    goal.max_force_n = max_force_n;
    return wait_with<Grip>(grip_client_, send_with<Grip>(grip_client_, goal));
  }

  Finished<Release> release(double width_m)
  {
    Release::Goal goal;
    goal.width_m = width_m;
    return wait_with<Release>(release_client_, send_with<Release>(release_client_, goal));
  }

  std::string namespace_;
  FakeMotionBackend * backend_{nullptr};
  FakeGripperBackend * gripper_{nullptr};
  std::unique_ptr<SkillServer> server_;
  rclcpp_action::Client<GoToPosition>::SharedPtr client_;
  rclcpp_action::Client<Grip>::SharedPtr grip_client_;
  rclcpp_action::Client<Release>::SharedPtr release_client_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
};

TEST_F(SkillServerTest, NamedTargetSucceedsWithJointsAndBudgetFromParameters)
{
  start();

  const FinishedGoal finished = send_and_wait(named_goal("home"));

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::SUCCESS);
  EXPECT_TRUE(finished.result.selected_candidate_id.empty());
  const JointTarget expected{{"joint_a", 0.0}, {"joint_b", 0.5}};
  EXPECT_EQ(backend_->planned_joints, expected);
  EXPECT_DOUBLE_EQ(backend_->planned_budget.count(), 1.5);
}

TEST_F(SkillServerTest, CandidateGoalReportsSelectedCandidate)
{
  start();
  backend_->candidate_costs = {{"b", 1.0}, {"a", 2.0}};
  GoToPosition::Goal goal;
  goal.candidates = {
    candidate_msg("a", std::numeric_limits<double>::quiet_NaN()), candidate_msg("b", 0.5)};

  const FinishedGoal finished = send_and_wait(goal);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(finished.result.selected_candidate_id, "b");
  ASSERT_EQ(backend_->planned_candidates.size(), 2u);
  EXPECT_TRUE(std::isnan(backend_->planned_candidates[0].quality));
  EXPECT_EQ(backend_->planned_candidates[1].tcp_pose.header.frame_id, "arm_base_link");
}

TEST_F(SkillServerTest, InvalidGoalIsAbortedWithInvalidGoal)
{
  start();

  const FinishedGoal finished = send_and_wait(GoToPosition::Goal{});

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::INVALID_GOAL);
  EXPECT_EQ(backend_->plan_calls, 0);
}

TEST_F(SkillServerTest, UnknownProfileIsAbortedWithInvalidGoal)
{
  start();
  GoToPosition::Goal goal;
  goal.candidates = {candidate_msg("a", 0.0)};
  goal.profile = 7;

  const FinishedGoal finished = send_and_wait(goal);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::INVALID_GOAL);
}

TEST_F(SkillServerTest, GoalWhileBusyIsAbortedWithBusyAndFirstGoalSucceeds)
{
  start();
  std::promise<void> started;
  std::promise<void> gate;
  auto gate_future = gate.get_future().share();
  backend_->during_execution = [&started, gate_future](const CancelCheck &) {
      started.set_value();
      gate_future.wait();
    };

  const auto first = send(named_goal("home"));
  ASSERT_EQ(started.get_future().wait_for(TIMEOUT), std::future_status::ready);
  const FinishedGoal second = send_and_wait(named_goal("home"));
  gate.set_value();
  const FinishedGoal first_finished = wait_for_result(first);

  EXPECT_EQ(second.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(second.result.outcome.code, OutcomeMsg::BUSY);
  EXPECT_EQ(first_finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(first_finished.result.outcome.code, OutcomeMsg::SUCCESS);
}

TEST_F(SkillServerTest, CanceledGoalEndsWithCanceledStatus)
{
  start();
  std::promise<void> started;
  // The fake stops "the arm" once the server sees the cancel request.
  backend_->during_execution = [this, &started](const CancelCheck & canceled) {
      started.set_value();
      const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
      while (!canceled() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      backend_->execution_result = {ExecutionStatus::Canceled, "stopped on request"};
    };

  const auto handle = send(named_goal("home"));
  ASSERT_EQ(started.get_future().wait_for(TIMEOUT), std::future_status::ready);
  auto cancel = client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(TIMEOUT), std::future_status::ready);
  const FinishedGoal finished = wait_for_result(handle);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::CANCELED);
  EXPECT_EQ(finished.result.outcome.message, "stopped on request");
}

TEST_F(SkillServerTest, ServerShutdownCancelsRunningGoal)
{
  start();
  std::promise<void> started;
  auto saw_cancel = std::make_shared<std::atomic<bool>>(false);
  backend_->during_execution = [this, &started, saw_cancel](const CancelCheck & canceled) {
      started.set_value();
      const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
      while (!canceled() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      saw_cancel->store(canceled());
      backend_->execution_result = {ExecutionStatus::Canceled, "stopped on shutdown"};
    };
  send(named_goal("home"));
  ASSERT_EQ(started.get_future().wait_for(TIMEOUT), std::future_status::ready);
  executor_->cancel();
  spin_thread_.join();

  const auto before = std::chrono::steady_clock::now();
  server_.reset();

  EXPECT_TRUE(saw_cancel->load());
  EXPECT_LT(std::chrono::steady_clock::now() - before, TIMEOUT / 2);
}

TEST_F(SkillServerTest, CanceledOutcomeWithoutCancelRequestIsAborted)
{
  // ROS allows the CANCELED status only after a cancel request.
  start();
  backend_->execution_result = {ExecutionStatus::Canceled, "stopped by someone else"};

  const FinishedGoal finished = send_and_wait(named_goal("home"));

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::CANCELED);
}

TEST_F(SkillServerTest, BackendExceptionAbortsWithInternalErrorAndLaterGoalsToo)
{
  start();
  backend_->during_execution = [](const CancelCheck &) {
      throw std::runtime_error("arm state unknown");
    };

  const FinishedGoal failed = send_and_wait(named_goal("home"));
  const FinishedGoal later = send_and_wait(named_goal("home"));

  EXPECT_EQ(failed.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(failed.result.outcome.code, OutcomeMsg::INTERNAL_ERROR);
  EXPECT_EQ(later.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(later.result.outcome.code, OutcomeMsg::INTERNAL_ERROR);
}

TEST_F(SkillServerTest, ReadsParametersDeclaredFromOverrides)
{
  // The MTC backend will need a node with automatically declared parameters.
  start(options_with(test_parameters(), true));

  const FinishedGoal finished = send_and_wait(named_goal("home"));

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_DOUBLE_EQ(backend_->planned_budget.count(), 1.5);
}

TEST_F(SkillServerTest, DefaultsWithoutOptionalParameters)
{
  start(options_with(gripper_parameters()));
  backend_->candidate_costs = {{"a", 1.0}};
  GoToPosition::Goal goal;
  goal.candidates = {candidate_msg("a", 0.0)};

  const FinishedGoal candidate = send_and_wait(goal);
  const FinishedGoal named = send_and_wait(named_goal("home"));

  EXPECT_EQ(candidate.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_DOUBLE_EQ(backend_->planned_budget.count(), 5.0);
  EXPECT_EQ(named.result.outcome.code, OutcomeMsg::INVALID_GOAL);
}

class SkillServerParameterTest : public SkillServerTest
{
protected:
  /// Expects the server to refuse to start with the test parameters plus `changed`.
  void expect_refused(const rclcpp::Parameter & changed)
  {
    auto parameters = test_parameters();
    for (auto & parameter : parameters) {
      if (parameter.get_name() == changed.get_name()) {
        parameter = changed;
      }
    }
    expect_refused_with(parameters, changed.get_name());
  }

  void expect_refused_with(
    const std::vector<rclcpp::Parameter> & parameters, const std::string & what)
  {
    auto node = make_node("skill_server", options_with(parameters));
    EXPECT_THROW(
      SkillServer(
        node, std::make_unique<FakeMotionBackend>(), std::make_unique<FakeGripperBackend>()),
      std::invalid_argument)
      << what;
  }
};

TEST_F(SkillServerParameterTest, RefusesInvalidParameters)
{
  expect_refused(rclcpp::Parameter("named_poses.home", std::vector<double>{0.0}));
  expect_refused(rclcpp::Parameter(
    "named_poses.home", std::vector<double>{0.0, std::numeric_limits<double>::quiet_NaN()}));
  expect_refused(
    rclcpp::Parameter("named_poses.joint_names", std::vector<std::string>{"joint_a", ""}));
  expect_refused(
    rclcpp::Parameter("named_poses.joint_names", std::vector<std::string>{"joint_a", "joint_a"}));
  expect_refused(rclcpp::Parameter("go_to_position.planning_budget_s", 0.0));
  expect_refused(rclcpp::Parameter("go_to_position.selection_weights.quality", -1.0));
  expect_refused(rclcpp::Parameter("gripper.open_gap_m", 0.1));
  expect_refused(rclcpp::Parameter("gripper.force_range_n", std::vector<double>{5.0}));
  expect_refused(rclcpp::Parameter("gripper.default_force_n", 100.0));
}

TEST_F(SkillServerParameterTest, RefusesMissingGripperParameters)
{
  for (const auto & missing : gripper_parameters()) {
    std::vector<rclcpp::Parameter> parameters;
    for (const auto & parameter : test_parameters()) {
      if (parameter.get_name() != missing.get_name()) {
        parameters.push_back(parameter);
      }
    }
    expect_refused_with(parameters, missing.get_name());
  }
}

TEST_F(SkillServerParameterTest, RefusesMissingBackend)
{
  auto node = make_node("skill_server", options_with(test_parameters()));
  EXPECT_THROW(
    SkillServer(node, nullptr, std::make_unique<FakeGripperBackend>()), std::invalid_argument);
  EXPECT_THROW(
    SkillServer(node, std::make_unique<FakeMotionBackend>(), nullptr), std::invalid_argument);
}

TEST_F(SkillServerTest, GripSucceedsWithTheDefaultForceFromParameters)
{
  start();
  gripper_->gap = 0.06;

  const Finished<Grip> finished = grip(0.03);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::SUCCESS);
  EXPECT_DOUBLE_EQ(gripper_->closed_width_m, 0.03);
  EXPECT_DOUBLE_EQ(gripper_->closed_force_n, 35.0);
}

TEST_F(SkillServerTest, GripOnNothingIsAbortedWithGripFailed)
{
  start();
  gripper_->grip_result = {ClosingStatus::Empty, "closed to 0.0 mm"};

  const Finished<Grip> finished = grip(0.03);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::GRIP_FAILED);
  EXPECT_EQ(finished.result.outcome.message, "closed to 0.0 mm");
}

TEST_F(SkillServerTest, GripForceOutsideTheConfiguredRangeIsInvalid)
{
  start();

  const Finished<Grip> finished = grip(0.03, 90.0);

  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::INVALID_GOAL);
  EXPECT_EQ(gripper_->close_calls, 0);
}

TEST_F(SkillServerTest, ReleaseOpensToTheConfiguredOpenGap)
{
  start();
  gripper_->gap = 0.01;

  const Finished<Release> finished = release(0.0);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_EQ(gripper_->opened_to_m.size(), 1u);
  EXPECT_DOUBLE_EQ(gripper_->opened_to_m[0], 0.085);
}

TEST_F(SkillServerTest, ReleaseUsesTheGapToleranceFromParameters)
{
  start();
  gripper_->gap = 0.0485;

  const Finished<Release> finished = release(0.05);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_EQ(gripper_->opened_to_m.size(), 1u);
}

TEST_F(SkillServerTest, GripWhileTheArmMovesIsBusy)
{
  start();
  std::promise<void> started;
  std::promise<void> gate;
  auto gate_future = gate.get_future().share();
  backend_->during_execution = [&started, gate_future](const CancelCheck &) {
      started.set_value();
      gate_future.wait();
    };

  const auto motion = send(named_goal("home"));
  ASSERT_EQ(started.get_future().wait_for(TIMEOUT), std::future_status::ready);
  const Finished<Grip> busy_grip = grip(0.03);
  const Finished<Release> busy_release = release(0.0);
  gate.set_value();
  const FinishedGoal motion_finished = wait_for_result(motion);

  EXPECT_EQ(busy_grip.result.outcome.code, OutcomeMsg::BUSY);
  EXPECT_EQ(busy_release.result.outcome.code, OutcomeMsg::BUSY);
  EXPECT_EQ(gripper_->close_calls, 0);
  EXPECT_EQ(motion_finished.result.outcome.code, OutcomeMsg::SUCCESS);
}

TEST_F(SkillServerTest, CanceledGripEndsWithCanceledStatus)
{
  start();
  std::promise<void> started;
  gripper_->during_motion = [this, &started](const CancelCheck & canceled) {
      started.set_value();
      const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
      while (!canceled() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      gripper_->grip_result = {ClosingStatus::Canceled, "fingers stopped"};
    };
  Grip::Goal goal;
  goal.width_m = 0.03;

  const auto handle = send_with<Grip>(grip_client_, goal);
  ASSERT_EQ(started.get_future().wait_for(TIMEOUT), std::future_status::ready);
  auto cancel = grip_client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(TIMEOUT), std::future_status::ready);
  const Finished<Grip> finished = wait_with<Grip>(grip_client_, handle);

  EXPECT_EQ(finished.status, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(finished.result.outcome.code, OutcomeMsg::CANCELED);
}

}  // namespace
}  // namespace manipulation_skill_server::test
