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

## Gripper backend

[`GripperCommandBackend`][backend] is the only one: every robot backend serves the action `gripper_controller/gripper_cmd` (`control_msgs/GripperCommand`) with the meaning of the real `gripper_node`.
In Isaac Sim the [gripper adapter][adapter] serves it.

| Field | Meaning |
| --- | --- |
| `command.position` | Target fingertip gap in metres |
| `command.max_effort` | Positive: grasp with this force. Negative: plain move. 0: the default force |
| `result.position` | Measured gap |
| `result.stalled` | An object is held |
| `result.reached_goal` | The command succeeded |

The gripper detects the object and keeps pressing it after the result, until its next command; a `Release` to the current gap ends the grip.

**Close** sends `width_m` with the force:

```text
SUCCEEDED, stalled ------------------------------> SUCCESS
SUCCEEDED, not stalled --------------------------> GRIP_FAILED
ABORTED, the next gap is below width_m ----------> GRIP_FAILED       closed past the object
ABORTED, wider or unknown gap -------------------> EXECUTION_FAILED  the gripper failed
```

**Open** sends the gap with a negative force; anything but `SUCCEEDED` is `EXECUTION_FAILED`.

- The gap comes from `joint_states`; one older than 1 s counts as unknown.
- A cancel request, or no result within 30 s, cancels the command.
  `CANCELED` needs the gripper's confirmation; without it the outcome is `EXECUTION_FAILED`.

The waits are not parameters; their defaults are in `GripperCommandTiming`.

## Known limits

- `Grip` needs the fingers more than 1 mm wider than `width_m`: otherwise the gripper only moves, and the result is `GRIP_FAILED`.
- Mock hardware has no contact, so `Grip` always ends with `GRIP_FAILED` there.
- Isaac Sim sets no force: `max_force_n` is validated but not applied.
  The finger drive presses with its stiffness times the remaining distance, at most 80 N.
- Not tested on the real WSG 50, including how it ends a grasp without an object.
- The width is not checked: an object of any width is `SUCCESS`, whatever `width_m` says.

[interfaces]: ../../src/manipulation_interfaces/README.md
[architecture]: architecture.md
[grip]: ../../src/manipulation_skill_server/include/manipulation_skill_server/grip.hpp
[release]: ../../src/manipulation_skill_server/include/manipulation_skill_server/release.hpp
[backend]: ../../src/manipulation_skill_server/include/manipulation_skill_server/gripper_command_backend.hpp
[adapter]: ../../src/manipulation_isaac_sim/README.md
