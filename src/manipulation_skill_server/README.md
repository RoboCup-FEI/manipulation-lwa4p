# manipulation_skill_server

The skill server of the manipulation subsystem: it executes `GoToPosition`, `Grip` and `Release` goals from [`manipulation_interfaces`][interfaces], the arm motions with the MoveIt Task Constructor (MTC).
It knows no robot; the LWA 4P configuration and launch files are in [`lwa4p_bringup`][bringup].

**Status:** `GoToPosition` works on mock hardware, Gazebo and Isaac Sim: named targets, and TCP candidates with `PTP` and `LIN`.
`Grip` and `Release` work in Isaac Sim; on mock hardware `Release` works and `Grip` finds no object.
The launch for the real arm is ready but not yet tested on it.

| Action | Does |
| --- | --- |
| `go_to_position` | Plans to all TCP candidates or one named pose within one time budget and executes the best plan |
| `grip` | Closes the fingers on an object and keeps pressing it |
| `release` | Opens the fingers to a gap, never closes them |

One goal runs at a time: a goal of any action that arrives meanwhile ends with `BUSY`.

## Documentation

- [Architecture][architecture]: layers, threads, goal lifecycle, errors, shutdown.
- [GoToPosition][go]: validation, planning with MTC, plan selection, execution, limits.
- [Grip and Release][gripper]: finger logic, the gripper backend, limits.
- [Parameters][parameters].
- [v2 roadmap][v2]: what comes next, what waits, what is dropped.

## Run locally

```bash
colcon build --packages-up-to lwa4p_bringup
source install/setup.bash
ros2 launch lwa4p_bringup skill_server.launch.py                  # mock hardware with RViz

# second terminal
source install/setup.bash
ros2 action send_goal /go_to_position manipulation_interfaces/action/GoToPosition "{named_target: work1}"
```

Gazebo, Isaac Sim, the real arm, gripper goals and goals with TCP candidates: [`lwa4p_bringup`][bringup].

## Test

```bash
colcon test --packages-select manipulation_skill_server
colcon test-result --verbose
```

The unit tests use fake motion and gripper backends, a fake `move_group` action server and a fake gripper, so they need no robot or simulator.
`test_mtc_motion_backend` plans with MTC on the LWA 4P model of `lwa4p_moveit_config`, with a fake `get_planning_scene` service in place of `move_group`.
Execution with MTC is checked live, on mock hardware and the simulators.

[interfaces]: ../manipulation_interfaces/README.md
[bringup]: ../lwa4p_bringup/README.md
[architecture]: ../../docs/manipulation_skill_server/architecture.md
[go]: ../../docs/manipulation_skill_server/go_to_position.md
[gripper]: ../../docs/manipulation_skill_server/grip_release.md
[parameters]: ../../docs/manipulation_skill_server/parameters.md
[v2]: ../../docs/manipulation_skill_server/v2_roadmap.md
