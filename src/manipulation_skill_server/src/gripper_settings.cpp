#include "manipulation_skill_server/gripper_settings.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace manipulation_skill_server
{

std::string gap_text(double gap_m)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f mm", gap_m * 1000.0);
  return text;
}

void GripperSettings::validate() const
{
  const bool all_finite = std::isfinite(max_gap_m) && std::isfinite(open_gap_m) &&
    std::isfinite(min_force_n) && std::isfinite(max_force_n) &&
    std::isfinite(default_force_n) && std::isfinite(gap_tolerance_m);
  if (!all_finite) {
    throw std::invalid_argument("the gripper settings must be finite");
  }
  if (open_gap_m <= 0.0 || open_gap_m > max_gap_m) {
    throw std::invalid_argument("the open gap must be positive and not above the maximum gap");
  }
  const bool force_order =
    0.0 < min_force_n && min_force_n <= default_force_n && default_force_n <= max_force_n;
  if (!force_order) {
    throw std::invalid_argument(
      "the gripping forces must satisfy 0 < minimum <= default <= maximum");
  }
  if (gap_tolerance_m < 0.0 || gap_tolerance_m >= open_gap_m) {
    throw std::invalid_argument(
      "the gap tolerance must not be negative and must be below the open gap");
  }
}

}  // namespace manipulation_skill_server
