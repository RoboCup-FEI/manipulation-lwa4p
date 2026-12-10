#pragma once

#include <memory>
#include <optional>
#include <string>

#include "manipulation_skill_server/gripper_backend.hpp"
#include "manipulation_skill_server/gripper_settings.hpp"
#include "manipulation_skill_server/task.hpp"
#include "manipulation_skill_server/types.hpp"

namespace manipulation_skill_server
{

/// @brief The goal of `Grip`, as received; `GripTask` validates it.
struct GripRequest
{
  /// The expected object width in metres.
  double width_m{0.0};
  /// The gripping force in newtons; 0 means the server's default.
  double max_force_n{0.0};
};

/// @brief The result of `Grip`.
struct GripResult
{
  Outcome outcome;
};

/// @brief Closes the gripper on an object at the current arm pose.
///
/// Order: validate the goal, check for cancellation, read the gap, close.
/// Fingers already narrower than the object width do not move: the result is `GRIP_FAILED`,
/// because closing them could only squeeze something smaller than the expected object.
class GripTask : public Task<GripResult>
{
public:
  /// @param context The link to the caller.
  /// @param request The goal as received.
  /// @param gripper The gripper backend; must outlive the task.
  /// @param settings The gripper configuration.
  GripTask(
    std::unique_ptr<TaskContext<GripResult>> context, GripRequest request,
    GripperBackend & gripper, const GripperSettings & settings);

protected:
  /// @throws Whatever the backend throws.
  GripResult run() override;

private:
  std::optional<std::string> find_goal_error() const;

  GripRequest request_;
  GripperBackend & gripper_;
  GripperSettings settings_;
};

}  // namespace manipulation_skill_server
