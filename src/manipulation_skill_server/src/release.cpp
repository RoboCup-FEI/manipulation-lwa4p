#include "manipulation_skill_server/release.hpp"

#include <cmath>
#include <optional>
#include <utility>

namespace manipulation_skill_server
{

Release::Result release(
  const Release::Goal & goal, GripperBackend & gripper, const GripperSettings & settings,
  const CancelCheck & canceled)
{
  const double width = goal.width_m;
  if (!std::isfinite(width) || width < 0.0 || width > settings.max_gap_m) {
    return make_result<Release::Result>(
      Outcome::INVALID_GOAL,
      "width_m must be 0 (the open width) or above 0 and at most " + gap_text(settings.max_gap_m));
  }
  if (canceled()) {
    return make_result<Release::Result>(Outcome::CANCELED, "canceled before the fingers moved");
  }

  const std::optional<double> gap = gripper.gap_m();
  if (!gap) {
    return make_result<Release::Result>(Outcome::EXECUTION_FAILED, "the gripper state is unknown");
  }
  const double target = width == 0.0 ? settings.open_gap_m : width;
  // Fingers already open enough still get a command, to their current gap: it ends a grip
  // that keeps pressing an object.
  const bool already_open = *gap + settings.gap_tolerance_m >= target;
  Outcome opened = gripper.open_to(already_open ? *gap : target, canceled);
  if (already_open && opened.code == Outcome::SUCCESS) {
    opened.message =
      "the fingers at " + gap_text(*gap) + " are already open to " + gap_text(target);
  }
  return make_result<Release::Result>(std::move(opened));
}

}  // namespace manipulation_skill_server
