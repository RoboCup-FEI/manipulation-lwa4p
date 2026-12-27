#!/usr/bin/env python3
"""
Measure how well DetectGrasps finds the rack tubes of the lab world in Isaac Sim.

Moves the arm to a named pose with GoToPosition, asks DetectGrasps for each tube, transforms the
TCP of each best candidate to world through TF and compares it in XY with the tube axes in the
world SDF (the Isaac Sim lab world is converted from it). Z is not compared: the TCP is the grasp
pose, 15 mm behind the fingertips, not the top of the cap.
The tubes are free bodies, so run it on a fresh start of the simulation.
"""

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
from manipulation_interfaces.action import GoToPosition
from perception_interfaces.action import DetectGrasps
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
import tf2_ros

# One request per tube, by its place in the image from scan_pose.
TARGETS = [
    'the blue cap tube on the left of the two tubes at the top of the image',
    'the blue cap tube on the right of the two tubes at the top of the image',
    'the blue cap tube on the left side of the image, in the upper half',
    'the blue cap tube in the centre of the image',
    'the left blue cap tube of the row of three tubes near the bottom of the image',
    'the middle blue cap tube of the row of three tubes near the bottom of the image',
    'the right blue cap tube of the row of three tubes near the bottom of the image',
    'the blue cap tube at the very bottom of the image',
]


def tube_axes(sdf_path):
    """Return {name: (x, y)} of the rack_tube_* models in the world SDF."""
    tubes = {}
    for model in ElementTree.parse(sdf_path).getroot().iter('model'):
        name = model.get('name', '')
        if name.startswith('rack_tube_'):
            x, y = (float(v) for v in model.find('pose').text.split()[:2])
            tubes[name] = (x, y)
    return tubes


def rotate(q, v):
    """Rotate vector v by the unit quaternion q (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return (
        (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - z * w) * v[1] + 2 * (x * z + y * w) * v[2],
        2 * (x * y + z * w) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - x * w) * v[2],
        2 * (x * z - y * w) * v[0] + 2 * (y * z + x * w) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
    )


class Checker:
    """ROS clients: GoToPosition, DetectGrasps and TF."""

    def __init__(self, node):
        self.node = node
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node)
        self.go_to = ActionClient(node, GoToPosition, '/go_to_position')
        self.detect = ActionClient(node, DetectGrasps, '/perception/detect_grasps')

    def call(self, client, goal):
        """Send a goal, wait for its result and return it."""
        if not client.wait_for_server(timeout_sec=10.0):
            sys.exit(f'action server for {type(goal).__name__} not available')
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent)
        result = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result)
        return result.result().result

    def move_to(self, pose_name):
        """Move the arm to a named pose; exit if it fails."""
        goal = GoToPosition.Goal()
        goal.named_target = pose_name
        goal.profile = GoToPosition.Goal.PTP
        outcome = self.call(self.go_to, goal).outcome
        if outcome.code != 0:
            sys.exit(f'GoToPosition {pose_name}: code {outcome.code} {outcome.message}')

    def best_tcp_in_world(self, target):
        """DetectGrasps for target; the best candidate's TCP position in world, or the outcome."""
        goal = DetectGrasps.Goal()
        goal.target = target
        goal.target_frame = 'arm_base_link'
        goal.require_target_frame = True
        result = self.call(self.detect, goal)
        if result.outcome.code != 0 or not result.candidates:
            return None, result.outcome
        tcp = result.candidates[0].tcp  # candidates are sorted by quality, best first
        frame = tcp.header.frame_id
        while not self.tf_buffer.can_transform('world', frame, Time()):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        t = self.tf_buffer.lookup_transform('world', frame, Time()).transform
        p = tcp.pose.position
        r = rotate(t.rotation, (p.x, p.y, p.z))
        world = (r[0] + t.translation.x, r[1] + t.translation.y, r[2] + t.translation.z)
        return world, result.outcome


def main():
    default_sdf = os.path.join(
        get_package_share_directory('lwa4p_gazebo'), 'worlds', 'lwa4p_lab_gz.sdf')
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--pose', default='scan_pose', help='named pose to look from')
    parser.add_argument('--no-move', action='store_true', help='keep the arm where it is')
    parser.add_argument('--match-mm', type=float, default=15.0,
                        help='a TCP this close to a tube axis in XY counts as that tube')
    parser.add_argument('--sdf', default=default_sdf, help='world SDF with the rack tubes')
    args = parser.parse_args()

    tubes = tube_axes(args.sdf)
    rclpy.init()
    node = rclpy.create_node('check_perception')
    checker = Checker(node)
    if not args.no_move:
        print(f'moving to {args.pose} ...', flush=True)
        checker.move_to(args.pose)

    found = {}  # tube -> smallest XY error [mm] among the requests that hit it
    for target in TARGETS:
        world, outcome = checker.best_tcp_in_world(target)
        if world is None:
            print(f'[{target}]\n  code {outcome.code}: {outcome.message}', flush=True)
            continue
        tube, (tx, ty) = min(
            tubes.items(), key=lambda kv: math.hypot(world[0] - kv[1][0], world[1] - kv[1][1]))
        error_mm = math.hypot(world[0] - tx, world[1] - ty) * 1000.0
        hit = error_mm <= args.match_mm
        print(f'[{target}]\n  tcp x={world[0]:.4f} y={world[1]:.4f} -> '
              f'{tube if hit else "no tube"}: {error_mm:.1f} mm in xy', flush=True)
        if hit:
            found[tube] = min(error_mm, found.get(tube, error_mm))

    missed = sorted(set(tubes) - set(found))
    print(f'\nfound {len(found)} of {len(tubes)} tubes, missed: {", ".join(missed) or "none"}')
    if found:
        errors = list(found.values())
        print(f'xy error: mean {sum(errors) / len(errors):.1f} mm, max {max(errors):.1f} mm')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if not missed else 1


if __name__ == '__main__':
    sys.exit(main())