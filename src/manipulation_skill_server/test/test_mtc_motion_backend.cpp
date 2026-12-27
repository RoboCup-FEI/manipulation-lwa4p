#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Eigen/Geometry"
#include "manipulation_skill_server/go_to_position.hpp"
#include "manipulation_skill_server/mtc_motion_backend.hpp"
#include "moveit/planning_scene/planning_scene.hpp"
#include "moveit/robot_model_loader/robot_model_loader.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "moveit_task_constructor_msgs/msg/solution.hpp"
#include "moveit_task_constructor_msgs/msg/sub_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace manipulation_skill_server::test
{
namespace
{

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
using Solution = moveit_task_constructor_msgs::msg::Solution;
using SubTrajectory = moveit_task_constructor_msgs::msg::SubTrajectory;

constexpr char ARM_GROUP[] = "arm";
constexpr char TCP_FRAME[] = "gripper_tcp";
// The LWA 4P poses of lwa4p_bringup's skill_server.yaml.
const std::vector<double> WORK1 = {0.0, 0.0, 1.4735, 0.0, 0.0, 0.0};
const std::vector<double> WORK2 = {0.0, -0.3094, 1.414, 0.8955, 0.0, 0.0};
// work2 with the wrist bent: away from the singularity of joint 5 at 0.
const std::vector<double> BENT_WRIST = {0.0, -0.3094, 1.414, 0.8955, 0.6, 0.0};

/// A sub-trajectory of two joints that move together, with (time in s, position) points.
SubTrajectory segment(const std::vector<std::pair<double, double>> & points)
{
  SubTrajectory segment;
  trajectory_msgs::msg::JointTrajectory & trajectory = segment.trajectory.joint_trajectory;
  trajectory.joint_names = {"joint_a", "joint_b"};
  for (const auto & [time, position] : points) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {position, position};
    point.time_from_start = rclcpp::Duration::from_seconds(time);
    trajectory.points.push_back(point);
  }
  return segment;
}

/// A solution as MTC builds it: the start state, a segment without joints, then `motions`.
Solution solution_of(const std::vector<SubTrajectory> & motions)
{
  Solution solution;
  solution.sub_trajectory.emplace_back();
  solution.sub_trajectory.insert(solution.sub_trajectory.end(), motions.begin(), motions.end());
  return solution;
}

TEST(FindTrajectoryError, AcceptsATimedMotion)
{
  EXPECT_FALSE(find_trajectory_error(solution_of({segment({{0.0, 0.0}, {0.5, 0.1}, {1.0, 0.2}})})));
}

// What all three planners return when the arm is already at the target.
TEST(FindTrajectoryError, AcceptsOnePointAtTheTarget)
{
  EXPECT_FALSE(find_trajectory_error(solution_of({segment({{0.0, 0.3}})})));
}

TEST(FindTrajectoryError, AcceptsTimeThatStandsWhileNothingMoves)
{
  EXPECT_FALSE(find_trajectory_error(solution_of({segment({{0.0, 0.3}, {0.0, 0.3}})})));
}

TEST(FindTrajectoryError, RejectsASolutionWithoutMotion)
{
  EXPECT_TRUE(find_trajectory_error(solution_of({})));
}

TEST(FindTrajectoryError, RejectsAMotionWithoutPoints)
{
  EXPECT_TRUE(find_trajectory_error(solution_of({segment({})})));
}

// A trajectory whose time parameterization failed: every point at time 0.
TEST(FindTrajectoryError, RejectsTimeThatStandsWhileTheJointsMove)
{
  EXPECT_TRUE(find_trajectory_error(solution_of({segment({{0.0, 0.0}, {0.0, 0.1}})})));
}

TEST(FindTrajectoryError, RejectsTimeThatRunsBack)
{
  EXPECT_TRUE(find_trajectory_error(solution_of({segment({{0.0, 0.0}, {0.5, 0.1}, {0.4, 0.2}})})));
}

TEST(FindTrajectoryError, RejectsPositionsThatAreNotFinite)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(find_trajectory_error(solution_of({segment({{0.0, 0.0}, {0.5, nan}})})));
}

TEST(FindTrajectoryError, RejectsPositionsThatDoNotMatchTheJoints)
{
  Solution solution = solution_of({segment({{0.0, 0.0}, {0.5, 0.1}})});
  solution.sub_trajectory.back().trajectory.joint_trajectory.points.back().positions.pop_back();
  EXPECT_TRUE(find_trajectory_error(solution));
}

struct Cancellation
{
  std::atomic<bool> requested{false};

  CancelCheck check()
  {
    return [this]() {return requested.load();};
  }
};

/// A get_planning_scene service in move_group's place, on its own node and thread, so that a
/// slow answer does not block the backend's node.
class FakePlanningScene
{
public:
  FakePlanningScene(
    const std::string & ros_namespace, moveit_msgs::msg::PlanningScene scene,
    std::chrono::milliseconds delay)
  : node_(std::make_shared<rclcpp::Node>("fake_move_group", ros_namespace)),
    scene_(std::move(scene)),
    delay_(delay)
  {
    service_ = node_->create_service<GetPlanningScene>(
      "get_planning_scene", [this](
        const std::shared_ptr<GetPlanningScene::Request>,
        std::shared_ptr<GetPlanningScene::Response> response) {
        std::this_thread::sleep_for(delay_);
        response->scene = scene_;
      });
    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() {executor_.spin();});
  }

  ~FakePlanningScene()
  {
    executor_.cancel();
    spin_thread_.join();
  }

private:
  rclcpp::Node::SharedPtr node_;
  moveit_msgs::msg::PlanningScene scene_;
  std::chrono::milliseconds delay_;
  rclcpp::Service<GetPlanningScene>::SharedPtr service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
};

/// The backend plans with the LWA 4P model and the MoveIt parameters the skill server gets
/// on mock hardware. Its node spins in its own thread, as in the skill server; the test thread
/// plays the worker.
class MtcMotionBackendTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}

  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// @param overrides Parameters on top of those of the skill server on mock hardware.
  explicit MtcMotionBackendTest(const std::vector<rclcpp::Parameter> & overrides = {})
  : namespace_(unique_namespace()),
    node_(std::make_shared<rclcpp::Node>("skill_server", namespace_, node_options(overrides)))
  {
    executor_.add_node(node_);
    spin_thread_ = std::thread([this]() {executor_.spin();});
    model_loader_ = std::make_unique<robot_model_loader::RobotModelLoader>(node_);
    model_ = model_loader_->getModel();
  }

  ~MtcMotionBackendTest() override
  {
    executor_.cancel();
    spin_thread_.join();
  }

  /// A namespace of this test only: a real move_group may run on the same ROS domain.
  static std::string unique_namespace()
  {
    static int counter = 0;
    return "/mtc_motion_backend_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(counter++);
  }

  static rclcpp::NodeOptions node_options(const std::vector<rclcpp::Parameter> & overrides)
  {
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.arguments({"--ros-args", "--params-file", MOVEIT_PARAMETERS_FILE});
    // The values of lwa4p_bringup's skill_server.yaml; the test cannot depend on lwa4p_bringup,
    // which depends on this package.
    std::vector<rclcpp::Parameter> parameters = {
      {"mtc.arm_group", ARM_GROUP},
      {"mtc.tcp_frame", TCP_FRAME},
      {"ompl.arm.longest_valid_segment_fraction", 0.0003},
    };
    parameters.insert(parameters.end(), overrides.begin(), overrides.end());
    options.parameter_overrides(parameters);
    return options;
  }

  /// @return A complete planning scene, as move_group sends it, with the arm at `positions`.
  moveit_msgs::msg::PlanningScene scene_at(const std::vector<double> & positions) const
  {
    planning_scene::PlanningScene scene(model_);
    moveit::core::RobotState & state = scene.getCurrentStateNonConst();
    state.setToDefaultValues();
    state.setJointGroupPositions(ARM_GROUP, positions);
    state.update();
    moveit_msgs::msg::PlanningScene message;
    scene.getPlanningSceneMsg(message);
    return message;
  }

  void start_move_group(
    const moveit_msgs::msg::PlanningScene & scene, std::chrono::milliseconds delay = 0ms)
  {
    move_group_ = std::make_unique<FakePlanningScene>(namespace_, scene, delay);
  }

  MtcMotionBackend & backend()
  {
    if (!backend_) {
      backend_ = std::make_unique<MtcMotionBackend>(node_);
    }
    return *backend_;
  }

  /// @return The TCP pose of the arm at `positions`, in the model frame.
  Eigen::Isometry3d tcp_pose_at(const std::vector<double> & positions) const
  {
    moveit::core::RobotState state(model_);
    state.setToDefaultValues();
    state.setJointGroupPositions(ARM_GROUP, positions);
    state.update();
    return state.getGlobalLinkTransform(TCP_FRAME);
  }

  TcpCandidate candidate(
    const std::string & id, const Eigen::Isometry3d & pose, const std::string & frame = "") const
  {
    const Eigen::Quaterniond rotation(pose.rotation());
    TcpCandidate candidate;
    candidate.id = id;
    candidate.tcp_pose.header.frame_id = frame.empty() ? model_->getModelFrame() : frame;
    candidate.tcp_pose.pose.position.x = pose.translation().x();
    candidate.tcp_pose.pose.position.y = pose.translation().y();
    candidate.tcp_pose.pose.position.z = pose.translation().z();
    candidate.tcp_pose.pose.orientation.x = rotation.x();
    candidate.tcp_pose.pose.orientation.y = rotation.y();
    candidate.tcp_pose.pose.orientation.z = rotation.z();
    candidate.tcp_pose.pose.orientation.w = rotation.w();
    candidate.quality = std::numeric_limits<double>::quiet_NaN();
    return candidate;
  }

  JointTarget joint_target(const std::vector<double> & positions) const
  {
    const std::vector<std::string> & names =
      model_->getJointModelGroup(ARM_GROUP)->getActiveJointModelNames();
    JointTarget target;
    for (std::size_t index = 0; index < names.size(); ++index) {
      target[names[index]] = positions[index];
    }
    return target;
  }

  /// @return A 10 cm cube centred at `position` in `frame`, to add to a scene.
  static moveit_msgs::msg::CollisionObject cube(
    const std::string & frame, const Eigen::Vector3d & position)
  {
    moveit_msgs::msg::CollisionObject cube;
    cube.header.frame_id = frame;
    cube.id = "cube";
    cube.operation = moveit_msgs::msg::CollisionObject::ADD;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.1, 0.1, 0.1};
    cube.primitives.push_back(box);
    geometry_msgs::msg::Pose pose;
    pose.position.x = position.x();
    pose.position.y = position.y();
    pose.position.z = position.z();
    cube.primitive_poses.push_back(pose);
    return cube;
  }

  static double seconds_since(Clock::time_point start)
  {
    return std::chrono::duration<double>(Clock::now() - start).count();
  }

  std::string namespace_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  std::unique_ptr<robot_model_loader::RobotModelLoader> model_loader_;
  moveit::core::RobotModelConstPtr model_;
  Cancellation cancellation_;
  std::unique_ptr<FakePlanningScene> move_group_;
  // Last: destroyed first, while the node still spins.
  std::unique_ptr<MtcMotionBackend> backend_;
};

/// The planning pipeline with RRTstar, which searches until its time runs out even when it
/// cannot reach the target, so planning takes exactly the time the backend gives it.
class MtcMotionBackendRrtStarTest : public MtcMotionBackendTest
{
protected:
  MtcMotionBackendRrtStarTest()
  : MtcMotionBackendTest({rclcpp::Parameter("ompl.arm.default_planner_config", "RRTstar")})
  {
  }
};

TEST_F(MtcMotionBackendTest, PlansToJointPositions)
{
  start_move_group(scene_at(WORK2));

  const PlanResult result =
    backend().plan_to_joints(joint_target(WORK1), 5s, cancellation_.check());

  ASSERT_EQ(result.plans.size(), 1u) << result.message;
  EXPECT_EQ(result.plans.front()->candidate_id, "");
  EXPECT_TRUE(std::isfinite(result.plans.front()->motion_cost));
  EXPECT_GT(result.plans.front()->motion_cost, 0.0);
}

TEST_F(MtcMotionBackendTest, PlansPtpToAReachableCandidate)
{
  start_move_group(scene_at(BENT_WRIST));
  std::vector<double> target = BENT_WRIST;
  target[0] += 0.3;

  const PlanResult result = backend().plan_to_candidates(
    {candidate("reachable", tcp_pose_at(target))}, GoToPosition::Goal::PTP, 5s,
    cancellation_.check());

  ASSERT_EQ(result.plans.size(), 1u) << result.message;
  EXPECT_EQ(result.plans.front()->candidate_id, "reachable");
  EXPECT_TRUE(std::isfinite(result.plans.front()->motion_cost));
}

TEST_F(MtcMotionBackendTest, UnreachableCandidateGetsNoPlanAndIsNamed)
{
  start_move_group(scene_at(BENT_WRIST));
  Eigen::Isometry3d far_away = tcp_pose_at(BENT_WRIST);
  far_away.translation().x() += 5.0;

  const PlanResult result = backend().plan_to_candidates(
    {candidate("far_away", far_away)}, GoToPosition::Goal::PTP, 2s, cancellation_.check());

  EXPECT_TRUE(result.plans.empty());
  EXPECT_NE(result.message.find("far_away"), std::string::npos) << result.message;
}

TEST_F(MtcMotionBackendTest, CandidateInAnUnknownFrameGetsNoPlanAndTheOthersDo)
{
  start_move_group(scene_at(BENT_WRIST));
  std::vector<double> target = BENT_WRIST;
  target[0] += 0.3;

  const PlanResult result = backend().plan_to_candidates(
    {candidate("lost", tcp_pose_at(target), "frame_nobody_publishes"),
      candidate("reachable", tcp_pose_at(target))},
    GoToPosition::Goal::PTP, 5s, cancellation_.check());

  ASSERT_EQ(result.plans.size(), 1u) << result.message;
  EXPECT_EQ(result.plans.front()->candidate_id, "reachable");
  EXPECT_NE(result.message.find("lost"), std::string::npos) << result.message;
}

TEST_F(MtcMotionBackendTest, MissingMoveGroupFailsWithinTheBudget)
{
  const Clock::time_point start = Clock::now();
  const PlanResult result =
    backend().plan_to_joints(joint_target(WORK1), 300ms, cancellation_.check());

  EXPECT_TRUE(result.plans.empty());
  EXPECT_NE(result.message.find("planning scene"), std::string::npos) << result.message;
  EXPECT_LT(seconds_since(start), 1.0);
}

TEST_F(MtcMotionBackendTest, CancelBeforePlanningReturnsAtOnceWithoutPlans)
{
  start_move_group(scene_at(WORK2));
  cancellation_.requested = true;

  const Clock::time_point start = Clock::now();
  const PlanResult result =
    backend().plan_to_joints(joint_target(WORK1), 5s, cancellation_.check());

  EXPECT_TRUE(result.plans.empty());
  EXPECT_LT(seconds_since(start), 0.5);
}

TEST_F(MtcMotionBackendTest, SceneMoveItCannotApplyCompletelyGetsNoPlan)
{
  // A cube in a frame the scene does not know: MoveIt cannot add it, so the scene would miss
  // this obstacle.
  moveit_msgs::msg::PlanningScene scene = scene_at(BENT_WRIST);
  scene.world.collision_objects.push_back(cube("frame_the_scene_lacks", Eigen::Vector3d::Zero()));
  ASSERT_FALSE(planning_scene::PlanningScene(model_).setPlanningSceneMsg(scene));
  start_move_group(scene);
  std::vector<double> target = BENT_WRIST;
  target[0] += 0.3;

  const PlanResult to_joints =
    backend().plan_to_joints(joint_target(target), 5s, cancellation_.check());
  const PlanResult to_candidates = backend().plan_to_candidates(
    {candidate("reachable", tcp_pose_at(target))}, GoToPosition::Goal::PTP, 5s,
    cancellation_.check());

  EXPECT_TRUE(to_joints.plans.empty());
  EXPECT_NE(to_joints.message.find("planning scene"), std::string::npos) << to_joints.message;
  EXPECT_TRUE(to_candidates.plans.empty());
  EXPECT_NE(to_candidates.message.find("planning scene"), std::string::npos)
    << to_candidates.message;
}

TEST_F(MtcMotionBackendTest, PlansWhenTheArmIsAlreadyAtTheTarget)
{
  start_move_group(scene_at(BENT_WRIST));
  const Eigen::Isometry3d here = tcp_pose_at(BENT_WRIST);

  const PlanResult to_joints =
    backend().plan_to_joints(joint_target(BENT_WRIST), 5s, cancellation_.check());
  const PlanResult ptp = backend().plan_to_candidates(
    {candidate("here", here)}, GoToPosition::Goal::PTP, 5s, cancellation_.check());
  const PlanResult lin = backend().plan_to_candidates(
    {candidate("here", here)}, GoToPosition::Goal::LIN, 5s, cancellation_.check());

  EXPECT_EQ(to_joints.plans.size(), 1u) << to_joints.message;
  EXPECT_EQ(ptp.plans.size(), 1u) << ptp.message;
  EXPECT_EQ(lin.plans.size(), 1u) << lin.message;
}

TEST_F(MtcMotionBackendRrtStarTest, JointTargetPlansOnlyInTheBudgetLeftAfterASlowScene)
{
  // The target puts the gripper into a cube: joint interpolation fails at once, and RRTstar
  // searches for all the time it gets.
  std::vector<double> target = BENT_WRIST;
  target[0] += 0.6;
  moveit_msgs::msg::PlanningScene scene = scene_at(BENT_WRIST);
  scene.world.collision_objects.push_back(
    cube(model_->getModelFrame(), tcp_pose_at(target).translation()));
  start_move_group(scene, 600ms);

  const Clock::time_point start = Clock::now();
  const PlanResult result =
    backend().plan_to_joints(joint_target(target), 1s, cancellation_.check());
  const double elapsed = seconds_since(start);

  EXPECT_TRUE(result.plans.empty());
  // A planner that got the whole budget after the scene would end after 1.6 s.
  EXPECT_LT(elapsed, 1.4);
}

// At work1 joint 5 is at 0, a wrist singularity: whether a straight line can start there
// depends on its direction (mock hardware, 2026-12-13).
TEST_F(MtcMotionBackendTest, LinFromTheWristSingularityAlongTheToolZ)
{
  start_move_group(scene_at(WORK1));
  const Eigen::Isometry3d target = tcp_pose_at(WORK1) * Eigen::Translation3d(0.0, 0.0, 0.01);

  const PlanResult result = backend().plan_to_candidates(
    {candidate("tool_z", target)}, GoToPosition::Goal::LIN, 5s, cancellation_.check());

  ASSERT_EQ(result.plans.size(), 1u) << result.message;
  EXPECT_EQ(result.plans.front()->candidate_id, "tool_z");
}

TEST_F(MtcMotionBackendTest, LinFromTheWristSingularityAlongTheToolXFails)
{
  start_move_group(scene_at(WORK1));
  const Eigen::Isometry3d target = tcp_pose_at(WORK1) * Eigen::Translation3d(0.01, 0.0, 0.0);

  const PlanResult result = backend().plan_to_candidates(
    {candidate("tool_x", target)}, GoToPosition::Goal::LIN, 5s, cancellation_.check());

  EXPECT_TRUE(result.plans.empty());
  EXPECT_NE(result.message.find("min_fraction"), std::string::npos) << result.message;
}

}  // namespace
}  // namespace manipulation_skill_server::test
