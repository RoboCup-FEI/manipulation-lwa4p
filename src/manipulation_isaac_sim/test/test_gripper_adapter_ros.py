"""The gripper adapter against a fake trajectory controller with fingers."""

import itertools
import os
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.action import GripperCommand
from manipulation_isaac_sim.gripper_adapter_ros import GripperAdapter
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

TIMEOUT_S = 15.0
PERIOD_S = 0.005
NAMESPACE_IDS = itertools.count()


class FakeGripper(Node):
    """
    Fingers that move to the last trajectory point and stop at an object, if there is one.

    A new goal ends the one before it, as in JointTrajectoryController. The stamps of
    joint_states run at `time_factor` of the wall time, as in a slow simulation.
    """

    def __init__(self, namespace: str):
        super().__init__('fake_gripper', namespace=namespace)
        self.gap_m = 0.05
        self.object_m = 0.0
        self.accept = True
        self.publish = True
        self.time_factor = 1.0
        self.goals = []
        self.active = None
        self._stamp_s = 100.0
        group = ReentrantCallbackGroup()
        self._publisher = self.create_publisher(JointState, 'joint_states', 10)
        self._server = ActionServer(
            self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory',
            self._execute, callback_group=group,
            goal_callback=lambda _: GoalResponse.ACCEPT if self.accept else GoalResponse.REJECT,
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(PERIOD_S, self._publish)

    def _publish(self):
        self._stamp_s += PERIOD_S * self.time_factor
        if not self.publish:
            return
        message = JointState(name=['arm_6_joint', 'gripper_joint'], position=[0.0, self.gap_m])
        message.header.stamp.sec = int(self._stamp_s)
        message.header.stamp.nanosec = int(self._stamp_s % 1.0 * 1e9)
        self._publisher.publish(message)

    def _execute(self, goal_handle):
        points = goal_handle.request.trajectory.points
        self.goals.append([point.positions[0] for point in points])
        self.active = goal_handle
        target = points[-1].positions[0]
        while self.context.ok() and self.active is goal_handle:
            if goal_handle.is_cancel_requested:
                self.active = None
                goal_handle.canceled()
                return FollowJointTrajectory.Result()
            step = 0.2 * PERIOD_S * self.time_factor
            gap = self.gap_m + min(max(target - self.gap_m, -step), step)
            self.gap_m = max(gap, self.object_m) if target < self.gap_m else gap
            if len(points) == 1 and self.gap_m == target:
                self.active = None
                goal_handle.succeed()
                return FollowJointTrajectory.Result()
            time.sleep(PERIOD_S)
        goal_handle.abort()
        return FollowJointTrajectory.Result()


class Setup:
    """The fake gripper, the adapter and a client, spinning in a namespace of their own."""

    def __init__(self):
        namespace = f'/gripper_adapter_{os.getpid()}_{next(NAMESPACE_IDS)}'
        self.fake = FakeGripper(namespace)
        self.adapter = GripperAdapter(
            namespace=namespace, parameter_overrides=[Parameter('speed_mps', value=0.1)])
        self.node = Node('client', namespace=namespace)
        self.client = ActionClient(self.node, GripperCommand, 'gripper_controller/gripper_cmd')
        self.executor = MultiThreadedExecutor(num_threads=12)
        for node in (self.fake, self.adapter, self.node):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        assert self.client.wait_for_server(timeout_sec=TIMEOUT_S)
        wait_for(lambda: self.adapter._fresh_sample() is not None)

    def close(self):
        self.fake.active = None
        self.executor.shutdown()
        self.thread.join()
        for node in (self.fake, self.adapter, self.node):
            node.destroy_node()

    def send(self, position: float, max_effort: float):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = max_effort
        answer = self.client.send_goal_async(goal)
        wait_for(answer.done)
        return answer.result()

    def command(self, position: float, max_effort: float):
        return finish(self.send(position, max_effort))


def wait_for(condition):
    deadline = time.monotonic() + TIMEOUT_S
    while not condition():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(PERIOD_S)


def finish(goal_handle):
    """Return the status and the result of a goal."""
    future = goal_handle.get_result_async()
    wait_for(future.done)
    return future.result().status, future.result().result


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def gripper():
    setup = Setup()
    yield setup
    setup.close()


def test_grasp_holds_and_keeps_pressing(gripper):
    gripper.fake.object_m = 0.015
    status, result = gripper.command(0.016, 35.0)
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert result.stalled and result.reached_goal
    assert result.position == pytest.approx(0.015)
    # Not to the width: the target inside the object makes the drive press.
    assert gripper.fake.goals == [[0.0, 0.0]]
    assert gripper.fake.active is not None


def test_grasp_without_an_object(gripper):
    status, result = gripper.command(0.015, 35.0)
    assert status == GoalStatus.STATUS_ABORTED
    assert not result.stalled and not result.reached_goal


def test_slow_simulation_is_no_stall(gripper):
    # The gap moves 0.2 mm per second of wall time here, but steadily in simulation time.
    gripper.fake.time_factor = 0.001
    gripper.fake.gap_m = 0.008
    gripper.fake.object_m = 0.006
    wait_for(lambda: gripper.adapter._fresh_sample().gap_m == 0.008)
    goal = gripper.send(0.006, 35.0)
    time.sleep(1.0)
    gripper.fake.time_factor = 1.0
    status, result = finish(goal)
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert result.position == pytest.approx(0.006)


def test_release_after_a_grasp(gripper):
    gripper.fake.object_m = 0.015
    gripper.command(0.015, 35.0)
    status, result = gripper.command(0.08, -1.0)
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert result.reached_goal and not result.stalled
    assert result.position == pytest.approx(0.08, abs=0.002)


def test_move_to_the_current_gap_ends_a_grasp(gripper):
    gripper.fake.object_m = 0.015
    gripper.command(0.015, 35.0)
    status, _ = gripper.command(0.015, -1.0)
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert gripper.fake.goals[-1] == [0.015]
    assert gripper.fake.active is None


def test_too_wide_a_target_is_clamped(gripper):
    status, _ = gripper.command(0.5, -1.0)
    assert status == GoalStatus.STATUS_SUCCEEDED
    assert gripper.fake.goals == [[0.0895]]


def test_cancel_stops_the_fingers(gripper):
    goal = gripper.send(0.0, 35.0)
    wait_for(lambda: gripper.fake.gap_m < 0.045)
    goal.cancel_goal_async()
    status, result = finish(goal)
    assert status == GoalStatus.STATUS_CANCELED
    assert not result.stalled
    assert gripper.fake.active is None
    assert gripper.fake.gap_m > 0.0


def test_lost_joint_states_stop_the_fingers(gripper):
    gripper.fake.object_m = 0.015
    goal = gripper.send(0.015, 35.0)
    gripper.fake.publish = False
    status, _ = finish(goal)
    assert status == GoalStatus.STATUS_ABORTED
    assert gripper.fake.active is None


def test_rejected_trajectory(gripper):
    gripper.fake.accept = False
    status, _ = gripper.command(0.015, 35.0)
    assert status == GoalStatus.STATUS_ABORTED


def test_not_finite_command_is_rejected(gripper):
    assert not gripper.send(float('nan'), 35.0).accepted
    assert gripper.fake.goals == []


def test_missing_controller(gripper, monkeypatch):
    monkeypatch.setattr(gripper.adapter._controller, 'wait_for_server', lambda timeout_sec: False)
    status, _ = gripper.command(0.015, 35.0)
    assert status == GoalStatus.STATUS_ABORTED
    assert gripper.fake.goals == []


def test_refuses_an_invalid_parameter():
    with pytest.raises(ValueError, match='speed_mps'):
        GripperAdapter(parameter_overrides=[Parameter('speed_mps', value=0.0)])
