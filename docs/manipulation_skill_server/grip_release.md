# Grip and Release

How `grip` and `release` goals move the fingers at the current arm pose.
The goal fields are in [`manipulation_interfaces`][interfaces]; goals end as described in [Architecture][architecture].
All widths are fingertip gaps in metres.

## Grip

The robot-independent part, [`grip()`][grip]:

```text
goal
 |
 v
validate -------- 0 < width_m <= gripper.max_gap_m ------------> INVALID_GOAL
 |                max_force_n 0 or within gripper.force_range_n
 v
cancel requested? ---------------------------------------------> CANCELED
gap unknown?      ---------------------------------------------> EXECUTION_FAILED
gap + gap_tolerance_m < width_m? ------------------------------> GRIP_FAILED, nothing moves
 |                                                               (open with Release first)
 v
GripperBackend::close(width_m, force or gripper.default_force_n)
 '--> SUCCESS | GRIP_FAILED | CANCELED | EXECUTION_FAILED
```

## Release

The robot-independent part, [`release()`][release]; it never closes the fingers:

```text
goal
 |
 v
validate -------- 0 <= width_m <= gripper.max_gap_m -----------> INVALID_GOAL
 |
 v
cancel requested? / gap unknown? ------------------------------> CANCELED / EXECUTION_FAILED
 |
 v
target = width_m, or gripper.open_gap_m if width_m is 0
 |
 +-- gap + gap_tolerance_m <  target --> GripperBackend::open_to(target)
 '-- gap + gap_tolerance_m >= target --> GripperBackend::open_to(current gap)
                                         ends a grip that still presses
                                         '--> SUCCESS | CANCELED | EXECUTION_FAILED
```

## Trajectory gripper backend

[`TrajectoryGripperBackend`][backend] drives a `JointTrajectoryController` on the gap joint, as the gripper in Isaac Sim has.
It reads the gap from `joint_states`; a gap older than 1 s counts as unknown.

**Close** sends one trajectory to gap 0 with a hold point one hour later, so the fingers keep pressing while the arm moves:

```text
gap
 ^
 |\
 | \  closing at speed_mps
 |  \________________________  fingers stop: the gap stays within 0.5 mm for 0.3 s
 |                               gap >  empty_gap_m --> SUCCESS, the goal stays active
 |                               gap <= empty_gap_m --> GRIP_FAILED
 +------------------------------------------------------------> t
    commanded: gap 0 after the travel time, held until +1 h
```

- Only gaps received after the command count for the stall.
- The fingers keep pressing until the next gripper command; a `Release` to the current gap ends the grip.
- A cancel request, a lost gap or no stall within travel time + 5 s cancels the goal and waits until the controller stops.

**Open** sends one trajectory to the target gap and waits for the controller's result, at most travel time + 5 s.

The timing values are not parameters; their defaults are in `TrajectoryGripperTiming`.

## Known limits

- This is the only gripper backend.
  On mock hardware (`GripperActionController`) and the real arm (`gripper_node`, `GripperCommand`) `Grip` and `Release` end with `EXECUTION_FAILED`; the [roadmap](v2_roadmap.md#one-gripper-interface) replaces it with one for `GripperCommand`.
- A position controller sets no force: `max_force_n` is validated but not applied.
  In Isaac Sim the finger drive presses with its stiffness times the remaining distance, at most 80 N.
- The width is not checked: the fingers stopping on anything wider than `empty_gap_m` is `SUCCESS`, whatever `width_m` says.

[interfaces]: ../../src/manipulation_interfaces/README.md
[architecture]: architecture.md
[grip]: ../../src/manipulation_skill_server/include/manipulation_skill_server/grip.hpp
[release]: ../../src/manipulation_skill_server/include/manipulation_skill_server/release.hpp
[backend]: ../../src/manipulation_skill_server/include/manipulation_skill_server/trajectory_gripper_backend.hpp
