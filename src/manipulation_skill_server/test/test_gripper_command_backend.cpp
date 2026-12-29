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
#include <vector>

#include "manipulation_skill_server/gripper_command_backend.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using namespace std::chrono_literals;
using GripperCommand = control_msgs::action::GripperCommand;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<GripperCommand>;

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

/// A gripper with the meaning of GripperCommand in grip_release.md: a positive force grasps, an
/// empty grasp closes fully and aborts, a negative force moves. joint_states carries the gap.
class FakeGripper
{
public:
  explicit FakeGripper(const rclcpp::Node::SharedPtr & node)
  {
    publisher_ = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    server_ = rclcpp_action::create_server<GripperCommand>(
      node, "gripper_controller/gripper_cmd",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperCommand::Goal>) {
        return accept ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](std::shared_ptr<ServerGoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<ServerGoalHandle> goal_handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++goals;
        last_effort = goal_handle->get_goal()->command.max_effort;
        active_ = goal_handle;
      });
    fingers_ = std::thread([this]() {move_fingers();});
  }

  ~FakeGripper()
  {
    stopping_ = true;
    fingers_.join();
  }

  std::atomic<bool> accept{true};
  std::atomic<bool> publish{true};
  /// Aborts every command without moving, as a gripper with an error.
  std::atomic<bool> broken{false};
  /// Aborts instead of confirming a cancel request.
  std::atomic<bool> aborts_on_cancel{false};
  /// Only moves, as the controller of mock hardware.
  std::atomic<bool> detects_objects{true};
  std::atomic<bool> stuck{false};
  std::atomic<double> gap_m{0.05};
  /// The object width between the fingers; NaN: no object.
  std::atomic<double> object_m{NO_OBJECT};
  std::atomic<int> goals{0};
  std::atomic<double> last_effort{0.0};

private:
  void move_fingers()
  {
    const auto period = 5ms;
    while (!stopping_) {
      std::this_thread::sleep_for(period);
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_) {
        step(0.2 * std::chrono::duration<double>(period).count());
      }
      if (publish) {
        sensor_msgs::msg::JointState message;
        message.name = {"arm_6_joint", JOINT};
        message.position = {0.0, gap_m.load()};
        publisher_->publish(message);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_) {
      active_->abort(std::make_shared<GripperCommand::Result>());
    }
  }

  void step(double step_m)
  {
    const auto result = std::make_shared<GripperCommand::Result>();
    if (active_->is_canceling()) {
      if (aborts_on_cancel) {
        active_->abort(result);
      } else {
        active_->canceled(result);
      }
      active_.reset();
      return;
    }
    if (broken) {
      active_->abort(result);
      active_.reset();
      return;
    }
    if (stuck) {
      return;
    }
    const bool grasp = detects_objects && active_->get_goal()->command.max_effort > 0.0;
    const double target = grasp ? 0.0 : active_->get_goal()->command.position;
    double gap = gap_m.load();
    gap = target > gap ? std::min(target, gap + step_m) : std::max(target, gap - step_m);
    const double object = object_m.load();
    const bool held = grasp && !std::isnan(object) && gap <= object;
    gap_m = held ? object : gap;
    if (!held && gap != target) {
      return;
    }
    result->position = gap_m;
    result->stalled = held;
    result->reached_goal = held || !grasp;
    if (result->reached_goal) {
      active_->succeed(result);
    } else {
      active_->abort(result);
    }
    active_.reset();
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp_action::Server<GripperCommand>::SharedPtr server_;
  std::mutex mutex_;
  std::shared_ptr<ServerGoalHandle> active_;
  std::thread fingers_;
  std::atomic<bool> stopping_{false};
};

/// Faster than the defaults.
GripperCommandTiming fast_timing()
{
  GripperCommandTiming timing;
  timing.answer_timeout = 2s;
  timing.motion_timeout = 5s;
  timing.stop_timeout = 2s;
  timing.state_timeout = 0.5s;
  return timing;
}

class GripperCommandBackendTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}

  static void TearDownTestSuite() {rclcpp::shutdown();}

  GripperCommandBackendTest()
  {
    static int counter = 0;
    name_space_ = "/gripper_test_" + std::to_string(::getpid()) + "_" + std::to_string(counter++);
    gripper_node_ = std::make_shared<rclcpp::Node>("fake_gripper", name_space_);
    fake_ = std::make_unique<FakeGripper>(gripper_node_);
    executor_.add_node(gripper_node_);
    spinner_ = std::thread([this]() {executor_.spin();});
  }

  ~GripperCommandBackendTest() override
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
      overrides.emplace_back("gripper_command." + name, value);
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
  GripperCommandBackend & backend()
  {
    backend_ = std::make_unique<GripperCommandBackend>(make_node(), timing_);
    const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;
    while (fake_->publish && !backend_->gap_m() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    return *backend_;
  }

  /// Requests a cancel shortly after the call.
  std::thread cancel_soon()
  {
    return std::thread([this]() {
               std::this_thread::sleep_for(100ms);
               cancellation_.requested = true;
    });
  }

  std::string name_space_;
  /// Parameters of the backend without the prefix `gripper_command.`.
  std::map<std::string, rclcpp::ParameterValue> parameters_{
    {"joint_name", rclcpp::ParameterValue(std::string(JOINT))},
  };
  GripperCommandTiming timing_ = fast_timing();
  rclcpp::Node::SharedPtr gripper_node_;
  std::unique_ptr<FakeGripper> fake_;
  std::vector<rclcpp::Node::SharedPtr> nodes_;
  std::unique_ptr<GripperCommandBackend> backend_;
  Cancellation cancellation_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
};

TEST_F(GripperCommandBackendTest, ReadsTheGapFromJointStates)
{
  fake_->gap_m = 0.042;
  const auto gap = backend().gap_m();
  ASSERT_TRUE(gap.has_value());
  EXPECT_NEAR(*gap, 0.042, 1e-9);
}

TEST_F(GripperCommandBackendTest, GapIsUnknownWithoutFreshFiniteJointStates)
{
  auto & gripper = backend();
  fake_->gap_m = std::numeric_limits<double>::infinity();
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(gripper.gap_m().has_value());
  fake_->gap_m = 0.04;
  std::this_thread::sleep_for(50ms);
  EXPECT_TRUE(gripper.gap_m().has_value());
  fake_->publish = false;
  std::this_thread::sleep_for(600ms);
  EXPECT_FALSE(gripper.gap_m().has_value());
}

TEST_F(GripperCommandBackendTest, GripOnAnObjectHolds)
{
  fake_->object_m = 0.03;
  const Outcome grip = backend().close(0.031, 35.0, cancellation_.check());
  EXPECT_EQ(grip.code, Outcome::SUCCESS) << grip.message;
  EXPECT_NE(grip.message.find("30.0 mm"), std::string::npos) << grip.message;
  EXPECT_DOUBLE_EQ(fake_->last_effort.load(), 35.0);
}

TEST_F(GripperCommandBackendTest, GripOnNothingIsEmpty)
{
  const Outcome grip = backend().close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.code, Outcome::GRIP_FAILED) << grip.message;
}

TEST_F(GripperCommandBackendTest, AGripperThatDetectsNoObjectNeverGrips)
{
  fake_->detects_objects = false;
  const Outcome grip = backend().close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.code, Outcome::GRIP_FAILED) << grip.message;
}

TEST_F(GripperCommandBackendTest, AFailedGripIsNoEmptyGrip)
{
  fake_->broken = true;
  const Outcome grip = backend().close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.code, Outcome::EXECUTION_FAILED) << grip.message;
}

TEST_F(GripperCommandBackendTest, AnAbortedGripWithoutAGapIsAFailure)
{
  auto & gripper = backend();
  fake_->publish = false;
  const Outcome grip = gripper.close(0.03, 35.0, cancellation_.check());
  EXPECT_EQ(grip.code, Outcome::EXECUTION_FAILED) << grip.message;
}

TEST_F(GripperCommandBackendTest, CancelDuringGripStopsTheFingers)
{
  auto & gripper = backend();
  std::thread canceller = cancel_soon();
  const Outcome grip = gripper.close(0.03, 35.0, cancellation_.check());
  canceller.join();
  EXPECT_EQ(grip.code, Outcome::CANCELED) << grip.message;
  EXPECT_GT(fake_->gap_m.load(), 0.01);
}

TEST_F(GripperCommandBackendTest, AnUnconfirmedCancelIsAFailure)
{
  fake_->aborts_on_cancel = true;
  auto & gripper = backend();
  std::thread canceller = cancel_soon();
  const Outcome opened = gripper.open_to(0.089, cancellation_.check());
  canceller.join();
  EXPECT_EQ(opened.code, Outcome::EXECUTION_FAILED) << opened.message;
}

TEST_F(GripperCommandBackendTest, StopsAMotionThatTakesTooLong)
{
  fake_->stuck = true;
  timing_.motion_timeout = 0.2s;
  const Outcome opened = backend().open_to(0.07, cancellation_.check());
  EXPECT_EQ(opened.code, Outcome::EXECUTION_FAILED);
  EXPECT_NE(opened.message.find("in time"), std::string::npos) << opened.message;
}

TEST_F(GripperCommandBackendTest, RejectedCommandFails)
{
  fake_->accept = false;
  EXPECT_EQ(backend().close(0.03, 35.0, cancellation_.check()).code, Outcome::EXECUTION_FAILED);
}

TEST_F(GripperCommandBackendTest, OpenIsAPlainMoveToTheTarget)
{
  fake_->gap_m = 0.01;
  const Outcome opened = backend().open_to(0.06, cancellation_.check());
  EXPECT_EQ(opened.code, Outcome::SUCCESS) << opened.message;
  EXPECT_NEAR(fake_->gap_m.load(), 0.06, 1e-9);
  EXPECT_LT(fake_->last_effort.load(), 0.0);
}

TEST_F(GripperCommandBackendTest, CancelBeforeSendingMovesNothing)
{
  auto & gripper = backend();
  cancellation_.requested = true;
  EXPECT_EQ(gripper.open_to(0.07, cancellation_.check()).code, Outcome::CANCELED);
  EXPECT_EQ(gripper.close(0.03, 35.0, cancellation_.check()).code, Outcome::CANCELED);
  EXPECT_EQ(fake_->goals, 0);
}

TEST_F(GripperCommandBackendTest, MissingGripperFails)
{
  parameters_["action"] = rclcpp::ParameterValue(std::string("no_such_gripper/gripper_cmd"));
  timing_.answer_timeout = 0.3s;
  const Outcome opened = backend().open_to(0.07, cancellation_.check());
  EXPECT_EQ(opened.code, Outcome::EXECUTION_FAILED);
  EXPECT_NE(opened.message.find("no_such_gripper"), std::string::npos) << opened.message;
}

TEST_F(GripperCommandBackendTest, RefusesInvalidParameters)
{
  parameters_["joint_name"] = rclcpp::ParameterValue(std::string());
  EXPECT_THROW(GripperCommandBackend{make_node()}, std::invalid_argument);
  parameters_.erase("joint_name");
  EXPECT_THROW(GripperCommandBackend{make_node()}, std::invalid_argument);
}

}  // namespace
}  // namespace manipulation_skill_server::test
