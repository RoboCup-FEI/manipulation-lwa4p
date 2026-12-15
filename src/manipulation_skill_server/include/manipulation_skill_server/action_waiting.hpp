#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>

#include "manipulation_skill_server/polling.hpp"
#include "manipulation_skill_server/task.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/client.hpp"
#include "rclcpp_action/client_goal_handle.hpp"

namespace manipulation_skill_server
{

/// @brief How sending a goal to a controller's action server ended.
enum class SendStatus
{
  Sent,      ///< The server accepted the goal.
  Canceled,  ///< The caller cancelled before the goal was sent; nothing moves.
  NoServer,  ///< The action server did not appear in time; nothing moves.
  Rejected,  ///< The server rejected the goal; nothing moves.
};

/// @brief The goal handle of a sent goal, or why there is none.
template<typename ActionT>
struct SentGoal
{
  SendStatus status{SendStatus::NoServer};
  /// Set only for `Sent`.
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;
};

/// @brief Waits for the action server, then sends a goal and waits for the answer.
///
/// The node's executor must spin in another thread: the client lives on the node.
/// @param client The action client.
/// @param goal The goal.
/// @param answer_timeout How long to wait for the server to appear and to answer.
/// @param cancellation Checked while waiting for the server and right before sending.
/// @param server_name The server's name for exception messages, such as "move_group".
/// @return The goal handle, or why nothing was sent.
/// @throws std::runtime_error if the server does not answer the goal: it may have started.
template<typename ActionT>
SentGoal<ActionT> send_goal(
  rclcpp_action::Client<ActionT> & client, const typename ActionT::Goal & goal,
  std::chrono::steady_clock::duration answer_timeout, const CancellationToken & cancellation,
  const std::string & server_name)
{
  const bool server_ready = wait_until(
    [&client]() {return client.action_server_is_ready();},
    std::chrono::steady_clock::now() + answer_timeout, cancellation);
  // Checked again right before sending: the last moment a cancel request keeps the joints still.
  if (cancellation.cancel_requested()) {
    return {SendStatus::Canceled, nullptr};
  }
  if (!server_ready) {
    return {SendStatus::NoServer, nullptr};
  }

  auto goal_future = client.async_send_goal(goal);
  if (goal_future.wait_for(answer_timeout) != std::future_status::ready) {
    throw std::runtime_error(server_name + " did not answer the goal");
  }
  auto handle = goal_future.get();
  if (!handle) {
    return {SendStatus::Rejected, nullptr};
  }
  return {SendStatus::Sent, handle};
}

/// @brief Asks the server to cancel a goal and waits until the server ends it.
/// @param client The action client of the goal.
/// @param handle The goal.
/// @param result_future The future from `async_get_result()` for this goal.
/// @param context The ROS context of the client's node.
/// @param stop_timeout How long the server may take to end the goal.
/// @param server_name The server's name for exception messages.
/// @return The result the server ended the goal with.
/// @throws std::runtime_error if ROS shuts down or the server does not end the goal in time:
///   the joints may still move.
template<typename ActionT>
typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult cancel_and_wait(
  rclcpp_action::Client<ActionT> & client,
  const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle,
  std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult> &
  result_future,
  const rclcpp::Context::SharedPtr & context, std::chrono::steady_clock::duration stop_timeout,
  const std::string & server_name)
{
  client.async_cancel_goal(handle);
  const auto stop_deadline = std::chrono::steady_clock::now() + stop_timeout;
  while (result_future.wait_for(POLL_PERIOD) != std::future_status::ready) {
    if (!rclcpp::ok(context)) {
      throw std::runtime_error(
        "ROS shut down while " + server_name + " stopped; the joints may still move");
    }
    if (std::chrono::steady_clock::now() > stop_deadline) {
      throw std::runtime_error(server_name + " did not stop the motion after a cancel request");
    }
  }
  return result_future.get();
}

/// @brief How waiting for a goal ended.
template<typename ActionT>
struct WaitedGoal
{
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult result;
  /// The deadline passed and the goal was canceled.
  bool timed_out{false};
  /// The goal was canceled, on the caller's request or at the deadline.
  bool stop_requested{false};
};

/// @brief Waits for the result of a goal; at the deadline or on a cancel request, cancels it
/// and waits until the server ends it.
///
/// A goal that ends at its target counts as such even if a stop was requested meanwhile:
/// check `result.code` first.
/// @param client The action client of the goal.
/// @param handle The goal.
/// @param context The ROS context of the client's node.
/// @param deadline When to stop the goal.
/// @param stop_timeout How long the server may take to end the goal after the cancel.
/// @param cancellation Polled while waiting.
/// @param server_name The server's name for exception messages.
/// @return The result and why it ended.
/// @throws std::runtime_error if ROS shuts down or the server does not end the goal in time
///   after the cancel: the joints may still move.
template<typename ActionT>
WaitedGoal<ActionT> wait_for_goal(
  rclcpp_action::Client<ActionT> & client,
  const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle,
  const rclcpp::Context::SharedPtr & context, std::chrono::steady_clock::time_point deadline,
  std::chrono::steady_clock::duration stop_timeout, const CancellationToken & cancellation,
  const std::string & server_name)
{
  auto result_future = client.async_get_result(handle);
  while (result_future.wait_for(POLL_PERIOD) != std::future_status::ready) {
    if (!rclcpp::ok(context)) {
      throw std::runtime_error(
        "ROS shut down during the motion of " + server_name + "; the joints may still move");
    }
    const bool timed_out = std::chrono::steady_clock::now() > deadline;
    if (timed_out || cancellation.cancel_requested()) {
      return {
        cancel_and_wait(client, handle, result_future, context, stop_timeout, server_name),
        timed_out, true};
    }
  }
  return {result_future.get(), false, false};
}

}  // namespace manipulation_skill_server
