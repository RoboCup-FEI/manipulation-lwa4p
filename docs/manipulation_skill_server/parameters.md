# Parameters

The parameters of `skill_server_node`.
[`lwa4p_bringup`][bringup] sets them for the LWA 4P in [`config/skill_server.yaml`][yaml].
The node exits with code 1 if a parameter is missing or invalid.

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
| `trajectory_gripper.speed_mps` | double | 0.05 | Speed of the commanded gap |
| `trajectory_gripper.empty_gap_m` | double | 0.003 | A grip stopping at or below this gap held nothing |

The node also needs:

- the MoveIt kinematics, joint limits and planning pipelines of the robot, with `robot_description_planning.default_velocity_scaling_factor` and `robot_description_planning.default_acceleration_scaling_factor`;
  `lwa4p_bringup` names RRTConnect as the OMPL planner instead of leaving it to MoveIt's default;
- the capability `move_group/ExecuteTaskSolutionCapability` in `move_group`;
- the gap on the topic `joint_states`; remap it if the robot publishes elsewhere.

[bringup]: ../../src/lwa4p_bringup/README.md
[yaml]: ../../src/lwa4p_bringup/config/skill_server.yaml
