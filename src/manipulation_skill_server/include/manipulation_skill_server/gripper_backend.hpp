#pragma once

#include <optional>

#include "manipulation_skill_server/outcome.hpp"
#include "manipulation_skill_server/polling.hpp"

namespace manipulation_skill_server
{

/// @brief Moves the fingers of a parallel gripper; implemented per gripper and simulator.
///
/// Widths are fingertip gaps in metres. The backend checks no goal: `grip()` and `release()`
/// validate against `GripperSettings` first.
class GripperBackend
{
public:
  virtual ~GripperBackend() = default;

  /// @return The current fingertip gap, or nothing if the gripper state is unknown.
  virtual std::optional<double> gap_m() = 0;

  /// @brief Closes the fingers on an object and waits until they stop.
  ///
  /// After `SUCCESS` the fingers keep pressing until the next command to the gripper.
  /// @param object_width_m The expected object width; a gripper that grasps by nominal width
  ///   needs it.
  /// @param force_n The gripping force within the gripper's range.
  /// @param canceled Polled while the fingers move.
  /// @return `SUCCESS` when the fingers stopped on an object; `GRIP_FAILED` when they closed
  ///   without one; `CANCELED` when the caller cancelled and the fingers stopped where they were;
  ///   `EXECUTION_FAILED` when the gripper failed or did not finish in time and was stopped.
  /// @throws std::runtime_error if the fingers are not known to have stopped.
  virtual Outcome close(double object_width_m, double force_n, const CancelCheck & canceled) = 0;

  /// @brief Opens the fingers to a gap at least as wide as the current one and waits until they
  /// stop.
  ///
  /// It ends a grip that keeps pressing an object, also when the gap is the current one.
  /// @param gap_m The target gap.
  /// @param canceled Polled while the fingers move.
  /// @return `SUCCESS`, `CANCELED` or `EXECUTION_FAILED`, as `MotionBackend::execute()`.
  /// @throws std::runtime_error if the fingers are not known to have stopped.
  virtual Outcome open_to(double gap_m, const CancelCheck & canceled) = 0;
};

}  // namespace manipulation_skill_server
