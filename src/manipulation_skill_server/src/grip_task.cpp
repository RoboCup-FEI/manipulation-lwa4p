#include "manipulation_skill_server/grip_task.hpp"

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace manipulation_skill_server
{

namespace
{

GripResult make_result(OutcomeCode code, std::string message)
{
  GripResult result;
  result.outcome = {code, std::move(message)};
  return result;
}

std::string force_text(double force_n)
{
  return std::to_string(static_cast<int>(std::lround(force_n))) + " N";
}

}  // namespace

GripTask::GripTask(
  std::unique_ptr<TaskContext<GripResult>> context, GripRequest request, GripperBackend & gripper,
  const GripperSettings & settings)
: Task<GripResult>(std::move(context)), request_(request), gripper_(gripper), settings_(settings)
{
}

GripResult GripTask::run()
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
  if (*gap + settings_.gap_tolerance_m() < request_.width_m) {
    return make_result(
      OutcomeCode::GripFailed, "the fingers at " + gap_text(*gap) +
                                 " are narrower than the object width " +
                                 gap_text(request_.width_m) + "; open them with Release first");
  }

  const double force_n =
    request_.max_force_n == 0.0 ? settings_.default_force_n() : request_.max_force_n;
  const ClosingResult grip = gripper_.close(request_.width_m, force_n, cancellation());
  switch (grip.status) {
    case ClosingStatus::Holding:
      return make_result(OutcomeCode::Success, grip.message);
    case ClosingStatus::Empty:
      return make_result(OutcomeCode::GripFailed, grip.message);
    case ClosingStatus::Canceled:
      return make_result(OutcomeCode::Canceled, grip.message);
    case ClosingStatus::Failed:
      return make_result(OutcomeCode::ExecutionFailed, grip.message);
  }
  return make_result(OutcomeCode::ExecutionFailed, grip.message);
}

std::optional<std::string> GripTask::find_goal_error() const
{
  const double width = request_.width_m;
  if (!std::isfinite(width) || width <= 0.0 || width > settings_.max_gap_m()) {
    return "width_m must be above 0 and at most " + gap_text(settings_.max_gap_m());
  }
  const double force = request_.max_force_n;
  const ForceRange & range = settings_.force_range();
  const bool force_valid =
    force == 0.0 || (std::isfinite(force) && range.min_n <= force && force <= range.max_n);
  if (!force_valid) {
    return "max_force_n must be 0 (the default) or within " + force_text(range.min_n) + " .. " +
           force_text(range.max_n);
  }
  return std::nullopt;
}

}  // namespace manipulation_skill_server
