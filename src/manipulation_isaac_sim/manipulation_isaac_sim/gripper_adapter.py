"""The logic of the gripper adapter, without ROS. Gaps are between the fingertips, in metres."""

from dataclasses import dataclass

# As the real gripper_node: a target less than this below the current gap is a plain move.
GRASP_MIN_CLOSING_M = 0.001
# Even a tiny gap change gets a short ramp instead of a step command.
MIN_TRAVEL_TIME_S = 0.1
# How long a grasp keeps pressing: the time of the hold point of its trajectory.
HOLD_S = 3600.0


@dataclass(frozen=True)
class GapSample:
    """One measured gap; the stamp is the time of the measurement in seconds."""

    gap_m: float
    stamp_s: float


def is_grasp(target_m: float, max_effort: float, gap_m: float) -> bool:
    """Return whether the real gripper_node would grasp on this command or only move."""
    return max_effort >= 0.0 and target_m < gap_m - GRASP_MIN_CLOSING_M


def travel_time(from_m: float, to_m: float, speed_mps: float) -> float:
    return max(MIN_TRAVEL_TIME_S, abs(to_m - from_m) / speed_mps)


def grasp_points(travel_time_s: float) -> list[tuple[float, float]]:
    """
    Return the trajectory of a grasp as (gap, time from start).

    It closes to 0, not to the object's width: a position drive presses only while its target
    is inside the object. The hold point keeps the goal active, and so the fingers pressing.
    """
    return [(0.0, travel_time_s), (0.0, travel_time_s + HOLD_S)]


def move_points(target_m: float, travel_time_s: float) -> list[tuple[float, float]]:
    return [(target_m, travel_time_s)]


class StallDetector:
    """Tells when the fingers stopped: the gap stays within a distance for a time."""

    def __init__(self, stall_time_s: float = 0.3, stall_distance_m: float = 0.0005):
        self._stall_time_s = stall_time_s
        self._stall_distance_m = stall_distance_m
        self._anchor = None

    def stopped(self, sample: GapSample) -> bool:
        """Take the next sample, or the same one again, and return whether the fingers stopped."""
        if (self._anchor is None
                or abs(sample.gap_m - self._anchor.gap_m) > self._stall_distance_m):
            self._anchor = sample
        return sample.stamp_s - self._anchor.stamp_s >= self._stall_time_s
