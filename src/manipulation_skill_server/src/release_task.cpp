#include "manipulation_skill_server/release_task.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace manipulation_skill_server
{

namespace
{

ReleaseResult make_result(OutcomeCode code, std::string message)
{
  ReleaseResult result;
  result.outcome = {code, std::move(message)};
  return result;
}

}  // namespace

ReleaseTask::ReleaseTask(
  std::unique_ptr<TaskContext<ReleaseResult>> context, ReleaseRequest request,
  GripperBackend & gripper, const GripperSettings & settings)
: Task<ReleaseResult>(std::move(context)), request_(request), gripper_(gripper), settings_(settings)
{
}

ReleaseResult ReleaseTask::run()
{
  if (const auto error = find_goal_error()) {
    return make_result(OutcomeCode::InvalidGoal, *error);
  }
  if (cancellation().cancel_requested()) {
    return make_result(OutcomeCode::Canceled, "canceled before the fingers moved");
  }

  const std::optional<double> gap = gripper_.gap_m();
  if (!gap) {
    return make_result(OutcomeCode::ExecutionFailed, "the gripper state is unknown");
  }
  const double target = request_.width_m == 0.0 ? settings_.open_gap_m() : request_.width_m;
  // Fingers already open enough still get a command, to their current gap: it ends a grip
  // that keeps pressing an object.
  const bool already_open = *gap + settings_.gap_tolerance_m() >= target;
  const ExecutionResult opened = gripper_.open_to(already_open ? *gap : target, cancellation());
  switch (opened.status) {
    case ExecutionStatus::Succeeded:
      if (already_open) {
        return make_result(
          OutcomeCode::Success,
          "the fingers at " + gap_text(*gap) + " are already open to " + gap_text(target));
      }
      return make_result(OutcomeCode::Success, opened.message);
    case ExecutionStatus::Canceled:
      return make_result(OutcomeCode::Canceled, opened.message);
    case ExecutionStatus::Failed:
      return make_result(OutcomeCode::ExecutionFailed, opened.message);
  }
  return make_result(OutcomeCode::ExecutionFailed, opened.message);
}

std::optional<std::string> ReleaseTask::find_goal_error() const
{
  const double width = request_.width_m;
  if (!std::isfinite(width) || width < 0.0 || width > settings_.max_gap_m()) {
    return "width_m must be 0 (the open width) or above 0 and at most " +
           gap_text(settings_.max_gap_m());
  }
  return std::nullopt;
}

}  // namespace manipulation_skill_server
