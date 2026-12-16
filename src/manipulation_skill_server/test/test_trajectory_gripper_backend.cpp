#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "manipulation_skill_server/trajectory_gripper_backend.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using namespace std::chrono_literals;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;

constexpr char JOINT[] = "gripper_joint";
constexpr std::chrono::seconds TIMEOUT{10};
constexpr double NO_OBJECT = std::numeric_limits<double>::quiet_NaN();

struct Cancellation
{
  std::atomic<bool> requested{false};

  CancelCheck check()
  {
    return [this]() {return requested.load();};
  }
};

/// A gripper controller and fingers in its place: the gap moves to the last trajectory point
/// at `speed_mps` and stops at an object, if there is one; joint_states carries the gap.
class FakeGripper
{
public:
  explicit FakeGripper(const rclcpp::Node::SharedPtr & node)
  {
    publisher_ = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    server_ = rclcpp_action::create_server<FollowJointTrajectory>(
      node, "gripper_controller/follow_joint_trajectory",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
        return accept ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](std::shared_ptr<ServerGoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<ServerGoalHandle> goal_handle) {start(goal_handle);});
    fingers_ = std::thread([this]() {move_fingers();});
  }

  ~FakeGripper()
  {
    stopping_ = true;
    fingers_.join();
  }

  std::atomic<bool> accept{true};
  std::atomic<bool> publish{true};
  std::atomic<double> gap_m{0.05};
  /// The object width between the fingers; NaN: no object.
  std::atomic<double> object_m{NO_OBJECT};
  double speed_mps{0.2};
  std::atomic<int> goals{0};

private:
  void start(const std::shared_ptr<ServerGoalHandle> & goal_handle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++goals;
    if (active_ && active_->is_active()) {
      active_->abort(std::make_shared<FollowJointTrajectory::Result>());
    }
    active_ = goal_handle;
    const auto & points = goal_handle->get_goal()->trajectory.points;
    target_m_ = points.back().positions.at(0);
    // A trajectory with a hold point never ends by itself, as a grip.
    ends_at_target_ = points.size() == 1;
  }

  void move_fingers()
  {
    const auto period = 5ms;
    while (!stopping_) {
      std::this_thread::sleep_for(period);
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_ && active_->is_active()) {
        step(std::chrono::duration<double>(period).count());
      }
      if (publish) {
        sensor_msgs::msg::JointState message;
        message.name = {"arm_6_joint", JOINT};
        message.position = {0.0, gap_m.load()};
        publisher_->publish(message);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_ && active_->is_active()) {
      active_->abort(std::make_shared<FollowJointTrajectory::Result>());
    }
  }

  void step(double dt)
  {
    const auto result = std::make_shared<FollowJointTrajectory::Result>();
    if (active_->is_canceling()) {
      active_->canceled(result);
      return;
    }
    double gap = gap_m.load();
    const double step_m = speed_mps * dt;
    gap = target_m_ > gap ? std::min(target_m_, gap + step_m) : std::max(target_m_, gap - step_m);
    const double object = object_m.load();
    if (!std::isnan(object) && target_m_ < object) {
      gap = std::max(gap, object);
    }
    gap_m = gap;
    if (ends_at_target_ && gap == target_m_) {
      active_->succeed(result);
    }
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr server_;
  std::mutex mutex_;
  std::shared_ptr<ServerGoalHandle> active_;
  double target_m_{0.0};
  bool ends_at_target_{false};
  std::thread fingers_;
  std::atomic<bool> stopping_{false};
};

class TrajectoryGripperBackendTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}

  static void TearDownTestSuite() {rclcpp::shutdown();}

  TrajectoryGripperBackendTest()
  {
    static int counter = 0;
    name_space_ = "/gripper_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++);
    gripper_node_ = std::make_shared<rclcpp::Node>("fake_gripper", name_space_);
    fake_ = std::make_unique<FakeGripper>(gripper_node_);
    executor_.add_node(gripper_node_);
    spinner_ = std::thread([this]() {executor_.spin();});
  }

  ~TrajectoryGripperBackendTest() override
  {
    executor_.cancel();
    spinner_.join();
  }

  /// A spinning node for the backend with the test's parameters.
  rclcpp::Node::SharedPtr make_node()
  {
    static int counter = 0;
    std::vector<rclcpp::Parameter> overrides;
    for (const auto & [name, value] : parameters_) {
      overrides.emplace_back("trajectory_gripper." + name, value);
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node =
      std::make_shared<rclcpp::Node>("backend_" + std::to_string(counter++), name_space_, options);
    executor_.add_node(node);
    nodes_.push_back(node);
    return node;
  }

  /// Creates the backend and waits for its first gap.
  TrajectoryGripperBackend & backend()
  {
    backend_ = std::make_unique<TrajectoryGripperBackend>(make_node());
    const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
    while (fake_->publish && !backend_->gap_m() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    return *backend_;
  }

  std::string name_space_;
  /// Parameters of the backend without the prefix `trajectory_gripper.`; fast for tests.
  std::map<std::string, rclcpp::ParameterValue> parameters_{
    {"joint_name", rclcpp::ParameterValue(std::string(JOINT))},
    {"speed_mps", rclcpp::ParameterValue(0.1)},
    {"stall_time_s", rclcpp::ParameterValue(0.15)},
    {"answer_timeout_s", rclcpp::ParameterValue(2.0)},
    {"timeout_margin_s", rclcpp::ParameterValue(2.0)},
    {"state_timeout_s", rclcpp::ParameterValue(0.5)},
  };
  rclcpp::Node::SharedPtr gripper_node_;
  std::unique_ptr<FakeGripper> fake_;
  std::vector<rclcpp::Node::SharedPtr> nodes_;
  std::unique_ptr<TrajectoryGripperBackend> backend_;
  Cancellation cancellation_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
};

TEST_F(TrajectoryGripperBackendTest, ReadsTheGapFromJointStates)
{
  fake_->gap_m = 0.042;
  const auto gap = backend().gap_m();
  ASSERT_TRUE(gap.has_value());
  EXPECT_NEAR(*gap, 0.042, 1e-9);
}

TEST_F(TrajectoryGripperBackendTest, GapIsUnknownWithoutJointStates)
{
  fake_->publish = false;
  EXPECT_FALSE(backend().gap_m().has_value());
  const ClosingResult grip = backend_->close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.status, ClosingStatus::Failed);
  EXPECT_EQ(fake_->goals, 0);
}

TEST_F(TrajectoryGripperBackendTest, NonFiniteGapIsUnknown)
{
  auto & gripper = backend();
  for (const double gap : {std::numeric_limits<double>::infinity(), NO_OBJECT}) {
    fake_->gap_m = gap;
    std::this_thread::sleep_for(50ms);
    EXPECT_FALSE(gripper.gap_m().has_value()) << gap;
  }
  fake_->gap_m = 0.04;
  std::this_thread::sleep_for(50ms);
  EXPECT_TRUE(gripper.gap_m().has_value());
}

TEST_F(TrajectoryGripperBackendTest, GripFailsWhenJointStatesStop)
{
  auto & gripper = backend();
  std::thread silencer([this]() {
      std::this_thread::sleep_for(50ms);
      fake_->publish = false;
    });
  const ClosingResult grip = gripper.close(0.03, 35.0, cancellation_.check());
  silencer.join();
  EXPECT_EQ(grip.status, ClosingStatus::Failed) << grip.message;
  // The grip was stopped, so the fingers no longer close.
  const double stopped_at = fake_->gap_m.load();
  std::this_thread::sleep_for(100ms);
  EXPECT_DOUBLE_EQ(fake_->gap_m.load(), stopped_at);
}

TEST_F(TrajectoryGripperBackendTest, GripOnAnObjectHolds)
{
  fake_->object_m = 0.03;
  const ClosingResult grip = backend().close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.status, ClosingStatus::Holding) << grip.message;
  EXPECT_NE(grip.message.find("30.0 mm"), std::string::npos) << grip.message;
}

TEST_F(TrajectoryGripperBackendTest, GripOnNothingIsEmpty)
{
  const ClosingResult grip = backend().close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.status, ClosingStatus::Empty) << grip.message;
  EXPECT_LT(fake_->gap_m.load(), 0.001);
}

TEST_F(TrajectoryGripperBackendTest, CancelDuringGripStopsTheFingers)
{
  auto & gripper = backend();
  std::thread canceller([this]() {
      std::this_thread::sleep_for(100ms);
      cancellation_.requested = true;
    });
  const ClosingResult grip = gripper.close(0.03, 35.0, cancellation_.check());
  canceller.join();
  EXPECT_EQ(grip.status, ClosingStatus::Canceled) << grip.message;
  const double stopped_at = fake_->gap_m.load();
  std::this_thread::sleep_for(100ms);
  EXPECT_DOUBLE_EQ(fake_->gap_m.load(), stopped_at);
  EXPECT_GT(stopped_at, 0.01);
}

TEST_F(TrajectoryGripperBackendTest, RejectedGripFails)
{
  fake_->accept = false;
  EXPECT_EQ(backend().close(0.03, 35.0, cancellation_.check()).status, ClosingStatus::Failed);
}

TEST_F(TrajectoryGripperBackendTest, OpenReachesTheTarget)
{
  fake_->gap_m = 0.01;
  const ExecutionResult opened = backend().open_to(0.06, cancellation_.check());
  EXPECT_EQ(opened.status, ExecutionStatus::Succeeded) << opened.message;
  EXPECT_NEAR(fake_->gap_m.load(), 0.06, 1e-9);
}

TEST_F(TrajectoryGripperBackendTest, OpenAfterAGripReleasesTheObject)
{
  fake_->object_m = 0.03;
  auto & gripper = backend();
  ASSERT_EQ(gripper.close(0.03, 35.0, cancellation_.check()).status, ClosingStatus::Holding);
  fake_->object_m = NO_OBJECT;
  const ExecutionResult opened = gripper.open_to(0.07, cancellation_.check());
  EXPECT_EQ(opened.status, ExecutionStatus::Succeeded) << opened.message;
  EXPECT_EQ(fake_->goals, 2);
}

TEST_F(TrajectoryGripperBackendTest, OpenToTheCurrentGapEndsAGrip)
{
  fake_->object_m = 0.03;
  auto & gripper = backend();
  ASSERT_EQ(gripper.close(0.03, 35.0, cancellation_.check()).status, ClosingStatus::Holding);
  const ExecutionResult opened = gripper.open_to(fake_->gap_m.load(), cancellation_.check());
  EXPECT_EQ(opened.status, ExecutionStatus::Succeeded) << opened.message;
  fake_->object_m = NO_OBJECT;
  std::this_thread::sleep_for(100ms);
  EXPECT_NEAR(fake_->gap_m.load(), 0.03, 1e-9);
}

TEST_F(TrajectoryGripperBackendTest, CancelBeforeSendingMovesNothing)
{
  auto & gripper = backend();
  cancellation_.requested = true;
  EXPECT_EQ(gripper.open_to(0.07, cancellation_.check()).status, ExecutionStatus::Canceled);
  EXPECT_EQ(gripper.close(0.03, 35.0, cancellation_.check()).status, ClosingStatus::Canceled);
  EXPECT_EQ(fake_->goals, 0);
}

TEST_F(TrajectoryGripperBackendTest, MissingControllerFails)
{
  parameters_["action"] = rclcpp::ParameterValue("no_such_controller/follow_joint_trajectory");
  parameters_["answer_timeout_s"] = rclcpp::ParameterValue(0.3);
  const ExecutionResult opened = backend().open_to(0.07, cancellation_.check());
  EXPECT_EQ(opened.status, ExecutionStatus::Failed);
  EXPECT_NE(opened.message.find("no_such_controller"), std::string::npos) << opened.message;
}

TEST_F(TrajectoryGripperBackendTest, RefusesInvalidParameters)
{
  parameters_["speed_mps"] = rclcpp::ParameterValue(0.0);
  EXPECT_THROW(TrajectoryGripperBackend{make_node()}, std::invalid_argument);
  parameters_["speed_mps"] = rclcpp::ParameterValue(0.1);
  parameters_["joint_name"] = rclcpp::ParameterValue(std::string());
  EXPECT_THROW(TrajectoryGripperBackend{make_node()}, std::invalid_argument);
  parameters_.erase("joint_name");
  EXPECT_THROW(TrajectoryGripperBackend{make_node()}, std::invalid_argument);
}

}  // namespace
}  // namespace manipulation_skill_server::test
