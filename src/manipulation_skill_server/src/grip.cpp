#include "manipulation_skill_server/grip.hpp"

#include <cmath>
#include <optional>
#include <string>

namespace manipulation_skill_server
{

namespace
{

using Result = Grip::Result;

std::string force_text(double force_n)
{
  return std::to_string(static_cast<int>(std::lround(force_n))) + " N";
}

std::optional<std::string> find_goal_error(
  const Grip::Goal & goal, const GripperSettings & settings)
{
  const double width = goal.width_m;
  if (!std::isfinite(width) || width <= 0.0 || width > settings.max_gap_m) {
    return "width_m must be above 0 and at most " + gap_text(settings.max_gap_m);
  }
  const double force = goal.max_force_n;
  const bool force_valid = force == 0.0 || (std::isfinite(force) && settings.min_force_n <= force &&
    force <= settings.max_force_n);
  if (!force_valid) {
    return "max_force_n must be 0 (the default) or within " + force_text(settings.min_force_n) +
           " .. " + force_text(settings.max_force_n);
  }
  return std::nullopt;
}

}  // namespace

Grip::Result grip(
  const Grip::Goal & goal, GripperBackend & gripper, const GripperSettings & settings,
  const CancelCheck & canceled)
{
  if (const auto error = find_goal_error(goal, settings)) {
    return make_result<Result>(Outcome::INVALID_GOAL, *error);
  }
  if (canceled()) {
    return make_result<Result>(Outcome::CANCELED, "canceled before the fingers moved");
  }

  const std::optional<double> gap = gripper.gap_m();
  if (!gap) {
    return make_result<Result>(Outcome::EXECUTION_FAILED, "the gripper state is unknown");
  }
  if (*gap + settings.gap_tolerance_m < goal.width_m) {
    return make_result<Result>(
      Outcome::GRIP_FAILED, "the fingers at " + gap_text(*gap) +
                              " are narrower than the object width " + gap_text(goal.width_m) +
                              "; open them with Release first");
  }

  const double force_n = goal.max_force_n == 0.0 ? settings.default_force_n : goal.max_force_n;
  return make_result<Result>(gripper.close(goal.width_m, force_n, canceled));
}

}  // namespace manipulation_skill_server
