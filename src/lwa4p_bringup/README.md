# lwa4p_bringup

Launch files and robot configuration of the [manipulation skill server](../manipulation_skill_server/README.md) for the Schunk LWA 4P.

| File | Contents |
| --- | --- |
| `launch/skill_server.launch.py` | A backend with MoveIt, and the skill server |
| `config/skill_server.yaml` | The MoveIt group, the TCP frame (`gripper_tcp`), the named poses, the OMPL collision-check step and the WSG 50 gripper of the LWA 4P |

The named poses `home`, `work1` and `work2` equal the SRDF states of `lwa4p_moveit_config` on 2026-11-22; they are ours and may change independently of Tomas's SRDF.
`scan_pose` puts the wrist camera 0.4 m above the tube rack in the lab world, looking down at all 8 caps.

`Grip` and `Release` work only with `backend:=isaac` for now, where `gripper_controller` is a joint trajectory controller.
On mock hardware and the real arm they end with `EXECUTION_FAILED` and nothing moves (see the [gripper limits](../../docs/manipulation_skill_server/grip_release.md#known-limits) of the skill server).

## Launch

```bash
ros2 launch lwa4p_bringup skill_server.launch.py                    # mock hardware with RViz
ros2 launch lwa4p_bringup skill_server.launch.py backend:=gazebo    # Gazebo Harmonic
ros2 launch lwa4p_bringup skill_server.launch.py backend:=isaac     # Isaac Sim, started before
ros2 launch lwa4p_bringup skill_server.launch.py backend:=real      # the real arm
```

On the real arm, someone stands at the E-stop, and the drives start disabled: enable them before the first goal with `ros2 service call /lwa4p_driver/enable std_srvs/srv/Trigger`.
CAN setup: the "Real robot" section of the [repository README](../../README.md).

| Argument | Default | Meaning |
| --- | --- | --- |
| `backend` | `mock` | `mock`: Tomas's `demo.launch.py`; `gazebo`: Tomas's `gazebo.launch.py`; `isaac`: `isaac_moveit.launch.py` of `manipulation_isaac_sim`; `real`: Tomas's `real.launch.py` |
| `rviz` | `true` | RViz with MoveIt |

Arguments of the backend's launch file pass through, for example `gui:=false` for Gazebo or `world:=table` for Isaac Sim.
Isaac Sim itself starts separately ([isaac_sim/README.md](../../isaac_sim/README.md)).
The launch file adds the MTC execution capability to the backend's `move_group` without changing the backend's launch file.

## Goals to try

```bash
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition "{named_target: work1}"
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition "{named_target: home}"
```

Press Ctrl-C in the `send_goal` terminal during a motion to cancel the goal.

A TCP candidate is a pose of `gripper_tcp` in any TF frame; a zero stamp means the latest transform.
From `work1`, the first goal moves the TCP 5 cm along its own x axis (`PTP`, profile 0), the second 5 cm along its z axis, out of the gripper, on a straight line (`LIN`, profile 1):

```bash
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition \
  "{profile: 0, candidates: [{id: a, quality: .nan, tcp_pose: {header: {frame_id: gripper_tcp},
    pose: {position: {x: 0.05}, orientation: {w: 1.0}}}}]}"
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition \
  "{profile: 1, candidates: [{id: a, quality: .nan, tcp_pose: {header: {frame_id: gripper_tcp},
    pose: {position: {z: 0.05}, orientation: {w: 1.0}}}}]}"
```

Gripper goals (Isaac Sim; widths in metres):

```bash
ros2 action send_goal /release manipulation_interfaces/action/Release "{width_m: 0.0}"   # open to 85 mm
ros2 action send_goal /grip manipulation_interfaces/action/Grip "{width_m: 0.03}"        # GRIP_FAILED without an object
ros2 action send_goal /release manipulation_interfaces/action/Release "{width_m: 0.05}"  # open to 50 mm
```

`LIN` cannot start in a wrist singularity (joint 5 at 0), which `home`, `work1` and `work2` are: the `PTP` goal leaves it first.
