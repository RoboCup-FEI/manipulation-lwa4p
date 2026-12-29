# manipulation_isaac_sim

The ROS 2 side of the Isaac Sim backend for the LWA 4P arm.
Dmitrii Ognev.

The Isaac Sim side (the simulator process, physics, scene) lives in [`isaac_sim/`](../../isaac_sim/README.md).

## Overview

- `urdf/lwa4p_isaac.urdf.xacro`: the robot description of this backend: Tomas's real-robot model with his defaults (lab obstacles, base column, camera collision box).
  It adds only `camera_color_optical_frame` and `camera_depth_optical_frame`, which `realsense2_camera` publishes on the real robot.
  `robot_state_publisher`, MoveIt and the Isaac importer all use it.
- `config/worlds.yaml`: what MoveIt sees in each Isaac Sim world.
  In `lab` it keeps the obstacles, as on the real robot.
  In `table` and `medical` the launch file removes them from the parsed URDF and adds the static models of the world's SDF file as `obstacle_*` links instead, with their collisions against each other and the mounted base disabled in the SRDF, as Tomas's SRDF does for his.
  `table` uses Tomas's `lwa4p_gazebo/worlds/lwa4p_table_gz.sdf`, `medical` our [`worlds/lwa4p_medical.sdf`](worlds/lwa4p_medical.sdf) with the table and the wall behind it.
  They are never switched off through the xacro argument `workspace_obstacles`, which would also swap the base column for a Gazebo workaround.
- `make_isaac_urdf`: writes the robot files for the Isaac Sim side into one directory: the URDF for the Isaac URDF importer, copies of its meshes, `isaac_controllers.yaml` and a `manifest.json`.
  The directory is self-contained, so Isaac Sim reads it without ROS, also when the ROS side runs in a container (`docker/run_jazzy_hybrid.sh`).
  `isaac_sim/run.sh` or `docker/run_jazzy_hybrid.sh` calls it on every start, so changes in Tomas's model reach the simulation without any committed copies.
  The URDF differs from the description only in what the importer needs:
  - `<ros2_control>` and `<gazebo>` tags removed;
  - the workspace obstacles removed (`obstacle_*` links fixed to `world`): the world has them as objects;
  - a 1 g mass on massless links with a collision shape (the real `camera_link`), so their colliders become rigid bodies;
  - mesh URIs replaced by absolute paths of the copies in the output directory;
  - a 1 g mass on massless links between other links (`arm_tool0`, `ftm_tool0`).
    The importer makes such links plain transforms, and the URDF export inside `isaacsim.ros2.control` then loses every joint below them, including the gripper;
  - the collision shapes of `config/collision_overrides.yaml` instead of the description's: the camera collides with the D435 body, not with Tomas's generous planning box;
  - with `--inertials datasheet` (the default), the link masses of `config/link_inertials.yaml`, with the centre of mass and the inertia tensor computed from each arm link's visual mesh (`mesh_inertia.py`: solid or thin shell) and from the camera's collision box.
    `--inertials urdf` keeps Tomas's inertials; `isaac_sim/run.sh` and `docker/run_jazzy_hybrid.sh` pass `ISAAC_INERTIALS` as this option ([`isaac_sim/README.md`](../../isaac_sim/README.md#masses)).

  The manifest holds the source digest (URDF and mesh bytes, the USD cache key), which inertials the URDF has, the URDF effort limits (the drive force limits), the SRDF collision pairs that MoveIt ignores (also ignored by PhysX), and the SRDF named states with their mimic joints (the start pose).
- `config/collision_overrides.yaml`: collision shapes for Isaac Sim only, with sources; now the D435 body from Intel's `realsense2_description`.
- `config/link_inertials.yaml`: the link masses and their mass models, with sources (the camera: Intel's 72 g): SCHUNK's LWA 4P manual (12 kg without the base) and ERB manual (3.9 and 1.8 kg per module); the split of the remaining 2.4 kg and of the ERB 115 is estimated as in [`DaverSVK/ARM_simulation`](https://github.com/DaverSVK/ARM_simulation).
- `config/isaac_controllers.yaml`: the controllers of the controller manager inside Isaac Sim, under the names MoveIt uses on every backend.
- `config/moveit_controllers.yaml`: the arm and the execution settings are the real robot's (`lwa4p_moveit_config`; a test fails when Tomas changes them).
  The gripper is a trajectory controller on `gripper_joint`, where the real robot has `GripperCommand`: Isaac Sim ships no gripper action controller.
- `gripper_adapter_node`: serves `GripperCommand` in front of that controller, with the [meaning of the real `gripper_node`](../../docs/manipulation_skill_server/grip_release.md#gripper-backend); parameters in `config/gripper_adapter.yaml`.
  - As there, a non-negative `max_effort` grasps only if the target is more than 1 mm below the current gap; otherwise it is a plain move.
  - A grasp closes until the fingers stop, whatever `command.position` says, and ends with `ABORTED` if they stop at `empty_gap_m` or below.
  - Stopped means within 0.5 mm for 0.3 s by the stamps of `joint_states`, so a slow simulation does not look like a stall.
- `launch/isaac_moveit.launch.py`: `robot_state_publisher`, the controller spawner, the gripper adapter, `move_group` and RViz, all with `use_sim_time`; `world:=lab|table|medical` (default `lab`) as `isaac_sim/run.sh --world`.

### ROS interface

| Name | Type | From |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/Clock` | Isaac Sim |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` in Isaac Sim |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | Isaac Sim |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory`, joint `gripper_joint` (fingertip gap) | Isaac Sim |
| `/gripper_controller/gripper_cmd` | `control_msgs/GripperCommand` | `gripper_adapter_node` |
| `/robot_description`, TF | | `robot_state_publisher` |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image`, `rgb8`, 640x480 | Isaac Sim: the wrist D435 ([`isaac_sim/simulation/camera.py`](../../isaac_sim/simulation/camera.py)) |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image`, `32FC1` in metres, aligned to colour | Isaac Sim |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | Isaac Sim |

The camera topics have the names and the frame (`camera_color_optical_frame`) of `realsense2_camera` on the real robot; their settings are in `camera` of [`isaac_sim/config/sim.yaml`](../../isaac_sim/config/sim.yaml).
Not yet: the FTM wrench, object poses.

## Build

```bash
colcon build --symlink-install   # in the repository root
```

## Run

```bash
# terminal 1: the simulator (see isaac_sim/README.md)
ISAACSIM_PATH=<Isaac Sim 6.2 directory> isaac_sim/run.sh
# terminal 2, after the simulator prints "[isaac_sim] running"
source install/setup.bash
ros2 launch manipulation_isaac_sim isaac_moveit.launch.py   # world:=table or medical as run.sh --world
```

Use the same `ROS_DOMAIN_ID` in both terminals.

## Tests

```bash
colcon test --packages-select manipulation_isaac_sim && colcon test-result --verbose
```

- `test_isaac_urdf.py`: the URDF preparation, without ROS.
- `test_gripper_adapter.py`: the logic of the gripper adapter, without ROS.
- `test_gripper_adapter_ros.py`: the adapter against a fake trajectory controller with fingers.
- `test_mesh_inertia.py`: the mesh mass properties against closed-form boxes, without ROS.
- `test_model_contract.py`: the joints, frames, SRDF groups, named states, workspace obstacles, controllers, the links of `link_inertials.yaml` (12 kg arm, valid inertia from Tomas's meshes) and of `collision_overrides.yaml` (each override inside Tomas's shape) our code relies on still exist in Tomas's model.
  After a `main → devel` sync, a failure here means Tomas renamed something; update our side, never his files.
