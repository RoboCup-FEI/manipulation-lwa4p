# manipulation_skill_server

The skill server of the manipulation subsystem: it executes `GoToPosition` goals from [`manipulation_interfaces`](../manipulation_interfaces/README.md) with the MoveIt Task Constructor (MTC).
It knows no robot; the LWA 4P configuration and launch files are in [`lwa4p_bringup`](../lwa4p_bringup/README.md).

**Status:** `GoToPosition` works on mock hardware, Gazebo and Isaac Sim: named targets, and TCP candidates with `PTP` and `LIN`.
The launch for the real arm is ready but not yet tested on it.
`Grip` and `Release` follow.

## Interface

### Action `go_to_position`

Type `manipulation_interfaces/action/GoToPosition`; the goal fields are described in [`manipulation_interfaces`](../manipulation_interfaces/README.md).

- The server plans to all candidates within one shared time budget, executes only the plan with the lowest selection cost, and never retries another candidate after a failed motion.
- Every goal ends with a result that carries an `Outcome`.
  A goal that arrives while another one runs ends at once with `BUSY`.
- The goal status agrees with the outcome code: `SUCCEEDED` with `SUCCESS`, `CANCELED` with `CANCELED`, `ABORTED` with every other code.
- A cancel request stops planning, or stops the arm during a motion.
- After `INTERNAL_ERROR` the server refuses every goal: the arm may be in an unknown state, so restart the server.

### Parameters

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `go_to_position.planning_budget_s` | double | 5.0 | Planning time of one goal, shared by all its candidates |
| `go_to_position.selection_weights.motion_cost` | double | 1.0 | Weight of the motion cost (joint-space path length) in the selection cost |
| `go_to_position.selection_weights.quality` | double | 1.0 | Weight of the candidate quality in the selection cost |
| `named_poses.names` | string array | none | Names a goal can use as `named_target` |
| `named_poses.joint_names` | string array | none | The joints of every named pose, in this order |
| `named_poses.<name>` | double array | none | Positions of pose `<name>` in radians; write doubles (`0.0`, not `0`) |
| `mtc.arm_group` | string | required | MoveIt planning group of the arm |
| `mtc.tcp_frame` | string | required | The link whose pose a `TcpCandidate` gives |
| `mtc.planning_pipeline` | string | `ompl` | Planning pipeline used where joint interpolation collides |
| `mtc.move_group_node` | string | `move_group` | Node whose URDF and SRDF the server copies |

The node also needs the MoveIt kinematics, joint limits and planning pipelines of the robot; `move_group` needs the capability `move_group/ExecuteTaskSolutionCapability`.
`lwa4p_bringup` sets all of this for the LWA 4P ([`config/skill_server.yaml`](../lwa4p_bringup/config/skill_server.yaml)).
The server exits with code 1 if a parameter is missing or invalid.

## Run locally

```bash
colcon build --packages-up-to lwa4p_bringup
source install/setup.bash
ros2 launch lwa4p_bringup skill_server.launch.py                  # mock hardware with RViz

# second terminal
source install/setup.bash
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition "{named_target: work1}"
```

Gazebo, Isaac Sim, the real arm and goals with TCP candidates: [`lwa4p_bringup`](../lwa4p_bringup/README.md).

## Test

```bash
colcon test --packages-select manipulation_skill_server
colcon test-result --verbose
```

The unit tests use a fake motion backend and a fake `move_group` action server, so they need no robot or simulator.
Planning with MTC is checked only live, on mock hardware and the simulators.

## Code

- `manipulation_skill_server_core`: the tasks and the task runner, plain C++17 without ROS or MoveIt.
- `manipulation_skill_server_ros`: message and parameter conversion, the action server.
- `manipulation_skill_server_mtc`: the motion backend on MTC and `move_group`.

How each part behaves and why is documented in its header.

## Known limits

- KDL does not converge reliably at a wrist singularity (joint 5 at 0), as in the LWA 4P poses `home`, `work1` and `work2`: `LIN` cannot start there, and `PTP` may fail to a pose whose only collision-free solutions are singular.
- The selection cost formula is a placeholder until consolidation D02.
- A cancel request during planning waits for the running planner call: at most 0.5 s for the IK search, at most the candidate's share of the budget for OMPL.
