#pragma once

#include "manipulation_interfaces/action/release.hpp"
#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server
{

using Release = manipulation_interfaces::action::Release;

/// @brief Opens the fingers to at least a gap at the current arm pose; never closes them.
///
/// Order: validate the goal, check for cancellation, read the gap, open if it is narrower than
/// the target by more than the gap tolerance. Otherwise the fingers get a command to their
/// current gap, which ends a grip that still presses an object, and the result is `SUCCESS`.
/// @param goal The goal as received.
/// @param gripper The gripper backend.
/// @param settings The gripper configuration.
/// @param canceled The caller's cancel request.
/// @return The result to deliver.
/// @throws Whatever the backend throws.
Release::Result release(
  const Release::Goal & goal, GripperBackend & gripper, const GripperSettings & settings,
  const CancelCheck & canceled);

}  // namespace manipulation_skill_server
