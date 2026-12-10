#pragma once

#include "manipulation_interfaces/action/go_to_position.hpp"
#include "manipulation_interfaces/action/grip.hpp"
#include "manipulation_interfaces/action/release.hpp"
#include "manipulation_interfaces/msg/outcome.hpp"
#include "manipulation_skill_server/go_to_position_task.hpp"
#include "manipulation_skill_server/grip_task.hpp"
#include "manipulation_skill_server/release_task.hpp"
#include "manipulation_skill_server/types.hpp"

namespace manipulation_skill_server
{

/// @brief Converts a received goal without validating it; `GoToPositionTask` validates.
///
/// A NaN quality becomes "no estimate"; the profile number is kept even if it is unknown.
/// @param goal The goal as received.
/// @return The request for the core.
GoToPositionRequest to_request(const manipulation_interfaces::action::GoToPosition::Goal & goal);

/// @param result The result of the core.
/// @return The action result.
manipulation_interfaces::action::GoToPosition::Result to_ros_result(
  const GoToPositionResult & result);

/// @brief Converts a received goal without validating it; `GripTask` validates.
/// @param goal The goal as received.
/// @return The request for the core.
GripRequest to_request(const manipulation_interfaces::action::Grip::Goal & goal);

/// @param result The result of the core.
/// @return The action result.
manipulation_interfaces::action::Grip::Result to_ros_result(const GripResult & result);

/// @brief Converts a received goal without validating it; `ReleaseTask` validates.
/// @param goal The goal as received.
/// @return The request for the core.
ReleaseRequest to_request(const manipulation_interfaces::action::Release::Goal & goal);

/// @param result The result of the core.
/// @return The action result.
manipulation_interfaces::action::Release::Result to_ros_result(const ReleaseResult & result);

/// @brief The only conversion of outcome codes to `Outcome.msg`.
/// @param outcome The outcome of the core.
/// @return The outcome message.
manipulation_interfaces::msg::Outcome to_msg(const Outcome & outcome);

/// @param code An outcome code.
/// @return Its constant name in `Outcome.msg`, such as "PLANNING_FAILED", for logs.
const char * to_string(OutcomeCode code);

}  // namespace manipulation_skill_server
