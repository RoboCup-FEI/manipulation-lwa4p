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

/// @brief The goal of `Release`, as received; `ReleaseTask` validates it.
struct ReleaseRequest
{
  /// The fingertip gap to open to, in metres; 0 means the server's open width.
  double width_m{0.0};
};

/// @brief The result of `Release`.
struct ReleaseResult
{
  Outcome outcome;
};

/// @brief Opens the fingers to at least a gap at the current arm pose; never closes them.
///
/// Order: validate the goal, check for cancellation, read the gap, open if it is narrower than
/// the target by more than the gap tolerance; otherwise `SUCCESS` without motion.
class ReleaseTask : public Task<ReleaseResult>
{
public:
  /// @param context The link to the caller.
  /// @param request The goal as received.
  /// @param gripper The gripper backend; must outlive the task.
  /// @param settings The gripper configuration.
  ReleaseTask(
    std::unique_ptr<TaskContext<ReleaseResult>> context, ReleaseRequest request,
    GripperBackend & gripper, const GripperSettings & settings);

protected:
  /// @throws Whatever the backend throws.
  ReleaseResult run() override;

private:
  std::optional<std::string> find_goal_error() const;

  ReleaseRequest request_;
  GripperBackend & gripper_;
  GripperSettings settings_;
};

}  // namespace manipulation_skill_server
