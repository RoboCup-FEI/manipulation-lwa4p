#pragma once

#include <optional>
#include <string>

#include "manipulation_skill_server/motion_backend.hpp"
#include "manipulation_skill_server/task.hpp"

namespace manipulation_skill_server
{

/// @brief How closing the fingers on an object ended; `GripTask` maps it to an `Outcome`.
enum class ClosingStatus
{
  Holding,   ///< The fingers stopped on an object and keep pressing it.
  Empty,     ///< The fingers closed without stopping on an object.
  Canceled,  ///< The caller cancelled; the fingers stopped where they were.
  Failed,    ///< The gripper reported an error or did not finish in time; the fingers stopped.
};

/// @brief The end of a closing motion with a readable cause.
struct ClosingResult
{
  ClosingStatus status{ClosingStatus::Failed};
  std::string message;
};

/// @brief Moves the fingers of a parallel gripper; implemented per gripper and simulator.
///
/// Widths are fingertip gaps in metres. The backend checks no goal: `GripTask` and
/// `ReleaseTask` validate against `GripperSettings` first.
class GripperBackend
{
public:
  virtual ~GripperBackend() = default;

  /// @return The current fingertip gap, or nothing if the gripper state is unknown.
  virtual std::optional<double> gap_m() = 0;

  /// @brief Closes the fingers on an object and waits until they stop.
  ///
  /// After `Holding` the fingers keep pressing until the next command to the gripper.
  /// @param object_width_m The expected object width; a gripper that grasps by nominal width
  ///   needs it.
  /// @param force_n The gripping force within the gripper's range.
  /// @param cancellation Polled while the fingers move.
  /// @return How the grip ended.
  /// @throws std::runtime_error if the fingers are not known to have stopped.
  virtual ClosingResult close(
    double object_width_m, double force_n, const CancellationToken & cancellation) = 0;

  /// @brief Opens the fingers to a gap at least as wide as the current one and waits until they
  /// stop.
  ///
  /// It ends a grip that keeps pressing an object, also when the gap is the current one.
  /// @param gap_m The target gap.
  /// @param cancellation Polled while the fingers move.
  /// @return How the motion ended.
  /// @throws std::runtime_error if the fingers are not known to have stopped.
  virtual ExecutionResult open_to(double gap_m, const CancellationToken & cancellation) = 0;
};

}  // namespace manipulation_skill_server
