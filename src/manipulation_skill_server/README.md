# manipulation_skill_server

The skill server of the manipulation subsystem: it executes `GoToPosition`, `Grip` and `Release` goals from [`manipulation_interfaces`](../manipulation_interfaces/README.md), the arm motions with the MoveIt Task Constructor (MTC).
It knows no robot; the LWA 4P configuration and launch files are in [`lwa4p_bringup`](../lwa4p_bringup/README.md).

**Status:** `GoToPosition` works on mock hardware, Gazebo and Isaac Sim: named targets, and TCP candidates with `PTP` and `LIN`.
`Grip` and `Release` work in Isaac Sim; holding a real object is not checked yet, since the Isaac worlds have no objects.
The launch for the real arm is ready but not yet tested on it.

## Interface

### Action `go_to_position`

Type `manipulation_interfaces/action/GoToPosition`; the goal fields are described in [`manipulation_interfaces`](../manipulation_interfaces/README.md).

- The server plans to all candidates within one shared time budget, executes only the plan with the lowest selection cost, and never retries another candidate after a failed motion.
- It plans in the planning scene of `move_group`; if MoveIt cannot apply all of that scene, for example an object in an unknown frame, the goal ends with `PLANNING_FAILED`.
- Of the plans to one target, a plan whose trajectory has no points, or whose time stands or runs back while the joints move, is skipped for the next cheapest.
- Every goal ends with a result that carries an `Outcome`.
  A goal that arrives while another one runs ends at once with `BUSY`.
- The goal status agrees with the outcome code: `SUCCEEDED` with `SUCCESS`, `CANCELED` with `CANCELED`, `ABORTED` with every other code.
- A cancel request stops planning, or stops the arm during a motion.
- After `INTERNAL_ERROR` the server refuses every goal: the arm may be in an unknown state, so restart the server.

### Actions `grip` and `release`

Types `manipulation_interfaces/action/Grip` and `Release`; they share the rules above with `go_to_position`.
One goal of any of the three actions runs at a time: a `Grip` during a motion ends with `BUSY`.

- `Grip` checks `width_m` and `max_force_n` against the `gripper.*` parameters, then closes the fingers.
  Fingers narrower than `width_m` (beyond `gripper.gap_tolerance_m`) do not move: `GRIP_FAILED`.
- `Grip` ends with `SUCCESS` when the fingers stop on an object and keep pressing it, with `GRIP_FAILED` when they close to `trajectory_gripper.empty_gap_m` or less.
- `Release` with `width_m` 0 opens to `gripper.open_gap_m`; fingers already as wide or wider (within `gripper.gap_tolerance_m`) get a command to their current gap, which ends a grip that still presses an object, and the result is `SUCCESS`.
- A cancel request stops the fingers where they are.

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
| `gripper.max_gap_m` | double | required | Widest fingertip gap; wider goals are invalid |
| `gripper.open_gap_m` | double | required | Gap of a `Release` with `width_m` 0 |
| `gripper.force_range_n` | double array | required | `[minimum, maximum]` force of a `Grip` |
| `gripper.default_force_n` | double | required | Force of a `Grip` with `max_force_n` 0 |
| `gripper.gap_tolerance_m` | double | 0.002 | How far below a target gap the fingers count as there |
| `trajectory_gripper.joint_name` | string | required | The joint whose position is the fingertip gap |
| `trajectory_gripper.action` | string | `gripper_controller/follow_joint_trajectory` | `FollowJointTrajectory` action of the gripper's controller |
| `trajectory_gripper.joint_states_topic` | string | `joint_states` | Topic that carries the gap |
| `trajectory_gripper.speed_mps` | double | 0.05 | Speed of the commanded gap |
| `trajectory_gripper.empty_gap_m` | double | 0.003 | A grip stopping at or below this gap held nothing |
| `trajectory_gripper.stall_time_s`, `stall_distance_m` | double | 0.3, 0.0005 | The fingers count as stopped after moving less than the distance for this long, in joint states that arrived after the command |
| `trajectory_gripper.hold_s` | double | 3600 | How long a grip keeps pressing if no other gripper command follows |
| `trajectory_gripper.answer_timeout_s`, `timeout_margin_s`, `state_timeout_s` | double | 5, 5, 1 | Waits for the controller, extra time per motion, age of a usable gap |

The node also needs the MoveIt kinematics, joint limits and planning pipelines of the robot; `move_group` needs the capability `move_group/ExecuteTaskSolutionCapability`.
`lwa4p_bringup` sets all of this for the LWA 4P ([`config/skill_server.yaml`](../lwa4p_bringup/config/skill_server.yaml)), and names the OMPL planner, RRTConnect, instead of leaving it to MoveIt's default.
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

Gripper goals need Isaac Sim (see Known limits); examples in [`lwa4p_bringup`](../lwa4p_bringup/README.md).

Gazebo, Isaac Sim, the real arm and goals with TCP candidates: [`lwa4p_bringup`](../lwa4p_bringup/README.md).

## Test

```bash
colcon test --packages-select manipulation_skill_server
colcon test-result --verbose
```

The unit tests use fake motion and gripper backends, a fake `move_group` action server and a fake gripper controller, so they need no robot or simulator.
`test_mtc_motion_backend` plans with MTC on the LWA 4P model of `lwa4p_moveit_config`, with a fake `get_planning_scene` service in place of `move_group`.
Execution with MTC is checked live, on mock hardware and the simulators.

## Code

- `manipulation_skill_server_core`: the functions `go_to_position()`, `grip()` and `release()`, the runner and the backend interfaces; plain C++17 on the message types of `manipulation_interfaces`, without `rclcpp` or MoveIt.
- `manipulation_skill_server_ros`: the parameters and the action servers, which hand every goal to the runner.
- `manipulation_skill_server_mtc`: the motion backend on MTC and `move_group`.
- `manipulation_skill_server_gripper`: the gripper backend on a `JointTrajectoryController` (`TrajectoryGripperBackend`).

How each part behaves and why is documented in its header.

## Known limits

- KDL does not converge reliably at a wrist singularity (joint 5 at 0), as in the LWA 4P poses `home`, `work1` and `work2`.
  Whether a `LIN` can start there depends on its direction: from `work1`, 1 cm along the tool Z plans, 1 cm along the tool X does not.
  `PTP` may fail to a pose whose only collision-free solutions are singular.
- The selection cost formula is a placeholder until consolidation D02.
- The only gripper backend drives a `JointTrajectoryController`, as in Isaac Sim. On mock hardware (`GripperActionController`) and on the real arm (`gripper_node`, `GripperCommand`) `Grip` and `Release` end with `EXECUTION_FAILED`; a `GripperCommand` backend follows Tomas's new driver.
- A position controller cannot set a force: `max_force_n` is validated but not applied; in Isaac Sim the finger drive presses with its stiffness times the remaining distance, at most 80 N.
- The planning budget and a cancel request do not interrupt a planner call that already runs: the IK search ends within 0.5 s and OMPL within the candidate's share of the budget, but joint interpolation and `CartesianPath` always run to their end.
- Right after the start, the server accepts goals before `move_group` has joint states of the arm; such a goal ends with `EXECUTION_FAILED`.
  Wait until `move_group` has them before the first goal.
