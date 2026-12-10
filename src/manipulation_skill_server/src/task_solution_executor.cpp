#include "manipulation_skill_server/task_solution_executor.hpp"

#include <chrono>
#include <string>
#include <utility>

#include "manipulation_skill_server/action_waiting.hpp"
#include "moveit/utils/moveit_error_code.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/create_client.hpp"

namespace manipulation_skill_server
{

namespace
{

using Clock = std::chrono::steady_clock;

Clock::duration to_clock(std::chrono::duration<double> duration)
{
  return std::chrono::duration_cast<Clock::duration>(duration);
}

std::chrono::duration<double> planned_duration_of(
  const moveit_task_constructor_msgs::msg::Solution & solution)
{
  double seconds = 0.0;
  for (const auto & sub_trajectory : solution.sub_trajectory) {
    const auto & points = sub_trajectory.trajectory.joint_trajectory.points;
    if (!points.empty()) {
      seconds += rclcpp::Duration(points.back().time_from_start).seconds();
    }
  }
  return std::chrono::duration<double>(seconds);
}

}  // namespace

TaskSolutionExecutor::TaskSolutionExecutor(rclcpp::Node::SharedPtr node, ExecutionTimeouts timeouts)
: node_(std::move(node)),
  timeouts_(timeouts),
  client_(rclcpp_action::create_client<ExecuteTaskSolution>(node_, "execute_task_solution"))
{
}

ExecutionResult TaskSolutionExecutor::execute(
  const moveit_task_constructor_msgs::msg::Solution & solution,
  const CancellationToken & cancellation)
{
  ExecuteTaskSolution::Goal goal;
  goal.solution = solution;
  const SentGoal<ExecuteTaskSolution> sent =
    send_goal(*client_, goal, to_clock(timeouts_.answer), cancellation, "move_group");
  switch (sent.status) {
    case SendStatus::Sent:
      break;
    case SendStatus::Canceled:
      return {ExecutionStatus::Canceled, "canceled before the motion started"};
    case SendStatus::NoServer:
      return {
        ExecutionStatus::Failed,
        "move_group has no execute_task_solution action; it needs "
        "move_group/ExecuteTaskSolutionCapability"};
    case SendStatus::Rejected:
      return {ExecutionStatus::Failed, "move_group rejected the motion"};
  }
  return wait_for_result(sent.handle, planned_duration_of(solution), cancellation);
}

ExecutionResult TaskSolutionExecutor::wait_for_result(
  const GoalHandle::SharedPtr & goal_handle, std::chrono::duration<double> planned_duration,
  const CancellationToken & cancellation)
{
  const WaitedGoal<ExecuteTaskSolution> waited = wait_for_goal(
    *client_, goal_handle, node_->get_node_base_interface()->get_context(),
    Clock::now() + to_clock(planned_duration + timeouts_.margin), to_clock(timeouts_.answer),
    cancellation, "move_group");

  // A motion that ended at its target counts, even if a stop was requested meanwhile.
  if (waited.result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    return {ExecutionStatus::Succeeded, ""};
  }
  if (waited.timed_out) {
    return {ExecutionStatus::Failed, "move_group did not finish the motion in time; stopped it"};
  }
  const std::string code_text =
    waited.result.result ? moveit::core::errorCodeToString(
                             moveit::core::MoveItErrorCode(waited.result.result->error_code)) :
    "no result";
  if (waited.stop_requested) {
    return {ExecutionStatus::Canceled, "stopped on a cancel request (" + code_text + ")"};
  }
  return {ExecutionStatus::Failed, "move_group aborted the motion: " + code_text};
}

}  // namespace manipulation_skill_server
