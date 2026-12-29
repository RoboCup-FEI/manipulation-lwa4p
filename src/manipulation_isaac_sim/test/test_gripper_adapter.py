"""The logic of the gripper adapter, without ROS."""

from manipulation_isaac_sim import gripper_adapter as logic
from manipulation_isaac_sim.gripper_adapter import GapSample
import pytest


@pytest.mark.parametrize(('target_m', 'max_effort', 'grasp'), [
    (0.015, 35.0, True),
    (0.015, 0.0, True),     # the default force
    (0.015, -1.0, False),   # negative: a plain move
    (0.080, 35.0, False),   # opening
    (0.050, 35.0, False),   # the current gap
    (0.0495, 35.0, False),  # less than 1 mm to close, as in gripper_node
])
def test_grasp_or_move(target_m, max_effort, grasp):
    assert logic.is_grasp(target_m, max_effort, gap_m=0.050) == grasp


def test_grasp_closes_fully_and_holds():
    points = logic.grasp_points(travel_time_s=1.0)
    assert [gap for gap, _ in points] == [0.0, 0.0]
    assert points[1][1] - points[0][1] == logic.HOLD_S


def test_travel_time():
    assert logic.travel_time(0.05, 0.0, speed_mps=0.05) == pytest.approx(1.0)
    assert logic.travel_time(0.05, 0.05, speed_mps=0.05) == logic.MIN_TRAVEL_TIME_S


def test_stall_needs_new_measurements():
    detector = logic.StallDetector(stall_time_s=0.3, stall_distance_m=0.0005)
    assert not any(detector.stopped(GapSample(0.02, 1.0)) for _ in range(100))
    assert not detector.stopped(GapSample(0.02, 1.2))
    assert detector.stopped(GapSample(0.0201, 1.3))


def test_moving_fingers_are_not_stalled():
    detector = logic.StallDetector(stall_time_s=0.3, stall_distance_m=0.0005)
    assert not any(
        detector.stopped(GapSample(0.05 - 0.005 * step, 0.1 * step)) for step in range(10))
