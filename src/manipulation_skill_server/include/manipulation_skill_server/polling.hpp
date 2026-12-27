#pragma once

#include <chrono>
#include <functional>
#include <thread>

namespace manipulation_skill_server
{

/// @brief Returns true once the caller of a running goal has asked to cancel it.
///
/// Safe to call from any thread; it must not block.
using CancelCheck = std::function<bool()>;

/// @brief How often the waits of the adapters check their condition and the cancel request.
constexpr std::chrono::milliseconds POLL_PERIOD{10};

/// @brief Waits until a condition holds, a deadline passes, or the caller asks to cancel.
///
/// Counts on the steady clock, not on ROS time, which stands still while a simulator is
/// paused.
/// @param ready The condition; checked every `POLL_PERIOD`, so it must not block.
/// @param deadline When to stop waiting.
/// @param canceled Checked every `POLL_PERIOD`.
/// @return true if the condition holds; false after the deadline or a cancel request.
template<typename ConditionT>
bool wait_until(
  const ConditionT & ready, std::chrono::steady_clock::time_point deadline,
  const CancelCheck & canceled)
{
  while (!ready()) {
    if (canceled() || std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(POLL_PERIOD);
  }
  return true;
}

}  // namespace manipulation_skill_server
