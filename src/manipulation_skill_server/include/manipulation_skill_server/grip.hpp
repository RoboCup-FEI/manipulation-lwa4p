#pragma once

#include "manipulation_interfaces/action/grip.hpp"
#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server
{

using Grip = manipulation_interfaces::action::Grip;

/// @brief Closes the gripper on an object at the current arm pose.
///
/// Order: validate the goal, check for cancellation, read the gap, close.
/// Fingers already narrower than the object width do not move: the result is `GRIP_FAILED`,
/// because closing them could only squeeze something smaller than the expected object.
/// @param goal The goal as received.
/// @param gripper The gripper backend.
/// @param settings The gripper configuration.
/// @param canceled The caller's cancel request.
/// @return The result to deliver.
/// @throws Whatever the backend throws.
Grip::Result grip(
  const Grip::Goal & goal, GripperBackend & gripper, const GripperSettings & settings,
  const CancelCheck & canceled);

}  // namespace manipulation_skill_server
