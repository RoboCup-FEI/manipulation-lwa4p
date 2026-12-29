"""The ROS interface of the gripper adapter: GripperCommand in front of a trajectory controller."""

from dataclasses import dataclass
import math
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.action import GripperCommand
from manipulation_isaac_sim import gripper_adapter as logic
from rclpy.action import ActionClient
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

POLL_PERIOD_S = 0.01
# Wall time for the controller to appear, to answer a goal and to stop after a cancel request.
ANSWER_TIMEOUT_S = 5.0
# A gap that arrived longer ago than this (wall time) counts as unknown.
STATE_TIMEOUT_S = 1.0
# Simulation time over the planned travel time; more than goal_time in isaac_controllers.yaml,
# so that the controller itself ends a blocked move.
TIMEOUT_MARGIN_S = 7.0


@dataclass(frozen=True)
class Outcome:
    """How a command ended: a GoalStatus, whether an object is held, and a text for the log."""

    status: int
    message: str
    stalled: bool = False


class GripperAdapter(Node):
    """Serves gripper_controller/gripper_cmd with the meaning of the real gripper_node."""

    def __init__(self, **node_arguments):
        super().__init__('gripper_adapter', **node_arguments)
        self._joint_name = self.declare_parameter('joint_name', 'gripper_joint').value
        self._max_gap_m = self._positive_parameter('max_gap_m', 0.0895)
        self._speed_mps = self._positive_parameter('speed_mps', 0.05)
        self._empty_gap_m = self._positive_parameter('empty_gap_m', 0.003)

        self._command_lock = threading.Lock()
        self._sample_lock = threading.Lock()
        self._sample = None
        self._sample_received = 0.0

        # A command waits in its callback while the others bring the gap and the answers.
        group = ReentrantCallbackGroup()
        self._controller = ActionClient(
            self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory',
            callback_group=group)
        self.create_subscription(
            JointState, 'joint_states', self._on_joint_state, 10, callback_group=group)
        self._server = ActionServer(
            self, GripperCommand, 'gripper_controller/gripper_cmd', self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)

    def _positive_parameter(self, name: str, default: float) -> float:
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be positive and finite')
        return value

    def _on_joint_state(self, message: JointState) -> None:
        if self._joint_name not in message.name:
            return
        gap = message.position[message.name.index(self._joint_name)]
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        with self._sample_lock:
            self._sample = logic.GapSample(gap, stamp) if math.isfinite(gap) else None
            self._sample_received = time.monotonic()

    def _fresh_sample(self) -> logic.GapSample | None:
        with self._sample_lock:
            if time.monotonic() - self._sample_received > STATE_TIMEOUT_S:
                return None
            return self._sample

    def _on_goal(self, goal: GripperCommand.Goal) -> GoalResponse:
        command = goal.command
        if math.isfinite(command.position) and math.isfinite(command.max_effort):
            return GoalResponse.ACCEPT
        self.get_logger().error('rejected a command that is not finite')
        return GoalResponse.REJECT

    def _execute(self, goal_handle) -> GripperCommand.Result:
        # One command after the other, as the real gripper_node.
        with self._command_lock:
            outcome = self._run(goal_handle)
            sample = self._fresh_sample()
        result = GripperCommand.Result()
        if sample is not None:
            result.position = sample.gap_m
        result.stalled = outcome.stalled
        result.reached_goal = outcome.status == GoalStatus.STATUS_SUCCEEDED
        if outcome.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(outcome.message)
            goal_handle.succeed()
        elif outcome.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(outcome.message)
            goal_handle.canceled()
        else:
            self.get_logger().warning(outcome.message)
            goal_handle.abort()
        return result

    def _run(self, goal_handle) -> Outcome:
        """Carry out one command and return when the fingers hold, stopped or failed."""
        if goal_handle.is_cancel_requested:
            return Outcome(GoalStatus.STATUS_CANCELED, 'canceled before the fingers moved')
        sample = self._fresh_sample()
        if sample is None:
            return aborted(f'no current gap of {self._joint_name}; nothing moved')

        command = goal_handle.request.command
        target = min(max(command.position, 0.0), self._max_gap_m)
        grasp = logic.is_grasp(target, command.max_effort, sample.gap_m)
        travel_time = logic.travel_time(sample.gap_m, 0.0 if grasp else target, self._speed_mps)
        if grasp:
            self.get_logger().info(
                f'grasp, expected width {millimetres(target)}; the force {command.max_effort:.0f} '
                'N is not applied: the finger drive in Isaac Sim decides')
            points = logic.grasp_points(travel_time)
        else:
            points = logic.move_points(target, travel_time)

        controller_goal, error = self._send(points)
        if controller_goal is None:
            return aborted(error)
        return self._wait(goal_handle, controller_goal, grasp, travel_time + TIMEOUT_MARGIN_S)

    def _send(self, points: list[tuple[float, float]]) -> tuple:
        """Send a trajectory; return the controller's goal handle, or None and the reason."""
        if not self._controller.wait_for_server(timeout_sec=ANSWER_TIMEOUT_S):
            return None, 'the gripper controller is not available; nothing moved'
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self._joint_name]
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=[gap], time_from_start=Duration(seconds=seconds).to_msg())
            for gap, seconds in points]
        answer = self._controller.send_goal_async(goal)
        if not self._wait_until_done(answer):
            # Stop it if the answer still comes: nobody waits for this motion any more.
            answer.add_done_callback(cancel_late_goal)
            return None, 'the gripper controller did not answer; the fingers may still move'
        if not answer.result().accepted:
            return None, 'the gripper controller rejected the command; nothing moved'
        return answer.result(), ''

    def _wait(self, goal_handle, controller_goal, grasp: bool, timeout_s: float) -> Outcome:
        ended = controller_goal.get_result_async()
        detector = logic.StallDetector()
        start = None
        while not ended.done():
            if goal_handle.is_cancel_requested:
                return self._stop(
                    controller_goal, ended, GoalStatus.STATUS_CANCELED, 'canceled')
            sample = self._fresh_sample()
            if sample is None or not self.context.ok():
                return self._stop(
                    controller_goal, ended, GoalStatus.STATUS_ABORTED,
                    f'lost the gap of {self._joint_name}')
            # The first sample here can be older than the command and proves nothing.
            start = start or sample
            if sample.stamp_s - start.stamp_s > timeout_s:
                return self._stop(
                    controller_goal, ended, GoalStatus.STATUS_ABORTED,
                    'the fingers did not finish in time')
            if grasp and sample.stamp_s > start.stamp_s and detector.stopped(sample):
                # The controller's goal stays active: the fingers press until the next command.
                if sample.gap_m > self._empty_gap_m:
                    return Outcome(
                        GoalStatus.STATUS_SUCCEEDED,
                        f'holding an object at {millimetres(sample.gap_m)}', stalled=True)
                return aborted(f'closed to {millimetres(sample.gap_m)} without an object')
            time.sleep(POLL_PERIOD_S)

        answer = ended.result()
        if not grasp and answer.status == GoalStatus.STATUS_SUCCEEDED:
            return Outcome(GoalStatus.STATUS_SUCCEEDED, 'moved to the target gap')
        return aborted(
            f'the gripper controller ended the motion: error {answer.result.error_code} '
            f'{answer.result.error_string}')

    def _stop(self, controller_goal, ended, status: int, reason: str) -> Outcome:
        """Stop the fingers where they are; the status holds only if the controller confirms."""
        controller_goal.cancel_goal_async()
        if self._wait_until_done(ended):
            return Outcome(status, f'{reason}; stopped the fingers')
        return aborted(f'{reason}; the controller did not confirm the stop, '
                       'the fingers may still move')

    def _wait_until_done(self, future) -> bool:
        deadline = time.monotonic() + ANSWER_TIMEOUT_S
        while not future.done() and self.context.ok() and time.monotonic() < deadline:
            time.sleep(POLL_PERIOD_S)
        return future.done()


def aborted(message: str) -> Outcome:
    return Outcome(GoalStatus.STATUS_ABORTED, message)


def cancel_late_goal(answer) -> None:
    if answer.result().accepted:
        answer.result().cancel_goal_async()


def millimetres(gap_m: float) -> str:
    return f'{gap_m * 1000.0:.1f} mm'
