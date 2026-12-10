#pragma once

#include <string>

namespace manipulation_skill_server
{

/// @param gap_m A gap or width in metres.
/// @return It as text in millimetres with one decimal, such as "12.5 mm", for messages.
std::string gap_text(double gap_m);

/// @brief The gripping force range in newtons.
struct ForceRange
{
  double min_n{0.0};
  double max_n{0.0};
};

/// @brief Server configuration of `Grip` and `Release`: what the gripper can do.
class GripperSettings
{
public:
  /// @param max_gap_m The widest fingertip gap.
  /// @param open_gap_m The gap `Release` opens to when its goal gives none.
  /// @param force_range The gripping forces a goal may ask for.
  /// @param default_force_n The force of a goal that asks for none.
  /// @param gap_tolerance_m How far below a target gap the fingers count as there.
  /// @throws std::invalid_argument unless all values are finite and
  ///   0 < open_gap_m <= max_gap_m, 0 < min_n <= default_force_n <= max_n,
  ///   0 <= gap_tolerance_m < open_gap_m.
  GripperSettings(
    double max_gap_m, double open_gap_m, ForceRange force_range, double default_force_n,
    double gap_tolerance_m);

  /// @return The widest fingertip gap.
  double max_gap_m() const {return max_gap_m_;}

  /// @return The gap `Release` opens to when its goal gives none.
  double open_gap_m() const {return open_gap_m_;}

  /// @return The gripping forces a goal may ask for.
  const ForceRange & force_range() const {return force_range_;}

  /// @return The force of a goal that asks for none.
  double default_force_n() const {return default_force_n_;}

  /// @return How far below a target gap the fingers count as there.
  double gap_tolerance_m() const {return gap_tolerance_m_;}

private:
  double max_gap_m_;
  double open_gap_m_;
  ForceRange force_range_;
  double default_force_n_;
  double gap_tolerance_m_;
};

}  // namespace manipulation_skill_server
