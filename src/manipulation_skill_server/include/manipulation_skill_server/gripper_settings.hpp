#pragma once

#include <string>

namespace manipulation_skill_server
{

/// @param gap_m A gap or width in metres.
/// @return It as text in millimetres with one decimal, such as "12.5 mm", for messages.
std::string gap_text(double gap_m);

/// @brief Server configuration of `Grip` and `Release`: what the gripper can do.
struct GripperSettings
{
  /// The widest fingertip gap.
  double max_gap_m{0.0};
  /// The gap `Release` opens to when its goal gives none.
  double open_gap_m{0.0};
  /// The gripping forces a goal may ask for.
  double min_force_n{0.0};
  double max_force_n{0.0};
  /// The force of a goal that asks for none.
  double default_force_n{0.0};
  /// How far below a target gap the fingers count as there.
  double gap_tolerance_m{0.002};

  /// @throws std::invalid_argument unless all values are finite and
  ///   0 < open_gap_m <= max_gap_m, 0 < min_force_n <= default_force_n <= max_force_n,
  ///   0 <= gap_tolerance_m < open_gap_m.
  void validate() const;
};

}  // namespace manipulation_skill_server
