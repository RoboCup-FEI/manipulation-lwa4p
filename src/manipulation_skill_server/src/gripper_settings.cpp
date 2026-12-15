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

GripperSettings::GripperSettings(
  double max_gap_m, double open_gap_m, ForceRange force_range, double default_force_n,
  double gap_tolerance_m)
: max_gap_m_(max_gap_m),
  open_gap_m_(open_gap_m),
  force_range_(force_range),
  default_force_n_(default_force_n),
  gap_tolerance_m_(gap_tolerance_m)
{
  const bool all_finite = std::isfinite(max_gap_m_) && std::isfinite(open_gap_m_) &&
    std::isfinite(force_range_.min_n) && std::isfinite(force_range_.max_n) &&
    std::isfinite(default_force_n_) && std::isfinite(gap_tolerance_m_);
  if (!all_finite) {
    throw std::invalid_argument("the gripper settings must be finite");
  }
  if (open_gap_m_ <= 0.0 || open_gap_m_ > max_gap_m_) {
    throw std::invalid_argument("the open gap must be positive and not above the maximum gap");
  }
  const bool force_order = 0.0 < force_range_.min_n && force_range_.min_n <= default_force_n_ &&
    default_force_n_ <= force_range_.max_n;
  if (!force_order) {
    throw std::invalid_argument(
      "the gripping forces must satisfy 0 < minimum <= default <= maximum");
  }
  if (gap_tolerance_m_ < 0.0 || gap_tolerance_m_ >= open_gap_m_) {
    throw std::invalid_argument(
      "the gap tolerance must not be negative and must be below the open gap");
  }
}

double GripperSettings::max_gap_m() const {return max_gap_m_;}

double GripperSettings::open_gap_m() const {return open_gap_m_;}

const ForceRange & GripperSettings::force_range() const {return force_range_;}

double GripperSettings::default_force_n() const {return default_force_n_;}

double GripperSettings::gap_tolerance_m() const {return gap_tolerance_m_;}

}  // namespace manipulation_skill_server
