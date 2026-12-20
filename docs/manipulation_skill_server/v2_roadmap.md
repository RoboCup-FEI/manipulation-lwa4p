# v2 roadmap

What comes after the current skill server.
How it works today is in the other documents of this directory; the contract is in the [consolidation][consolidation].
`dmitriiognev` and `yomvol` went through the first version of this roadmap on 2026-12-18; the decisions below are by `dmitriiognev`, 2026-12-20, unless dated otherwise.

## Goal until the end of January 2027

A pick-and-place demo in Isaac Sim for the qualification video, with at least the whole chain from a detected object to the pick.
It runs in two containers: perception with the behaviour tree (AI team), and manipulation.

- Isaac Sim is the main backend.
- The real arm is the second one and waits in the backlog.
- Gazebo is not used.
- Integration with the AI team comes first, navigation later.

## Next

### One gripper interface

Every backend serves the same action, `gripper_controller/gripper_cmd` (`control_msgs/GripperCommand`), and the server has one gripper backend for it.
The real `gripper_node` and the mock controller already serve this action.
In Isaac Sim a small adapter serves it in front of the trajectory controller; the stall detection and the pressing of `TrajectoryGripperBackend` move there, and that backend goes.

The meaning is that of the real `gripper_node`:

| Field | Meaning |
| --- | --- |
| `command.position` | Target fingertip gap in metres |
| `command.max_effort` | Positive: grasp with this force. Negative: plain move. 0: the default force |
| `result.position` | Measured gap |
| `result.stalled` | An object is held |
| `result.reached_goal` | The command succeeded |

- The fingers keep pressing after the result, until the next command.
- The trajectory controller cannot set a force: the adapter ignores `max_effort` as a force and logs it.
- Mock hardware has no contact, so it cannot show a successful `Grip`.

### Holding state

One monitor in the server watches the finger gap from a successful `Grip` until the next `Grip` or `Release`, during goals and between them.
The object is lost when the gap leaves the held width for longer than a debounce time.
The monitor then does two things:

1. It publishes `PART_LOST`, always.
2. If a `GoToPosition` goal is running, the server stops the arm and ends the goal with a new code, `OBJECT_LOST` (status `ABORTED`).
   It does not wait for the behaviour tree to cancel.

Only the moment of the loss ends a goal.
A goal that starts after it runs normally, so the behaviour tree can move the arm away while the state is still `PART_LOST`.
`Release` opens the fingers on purpose and never ends with `OBJECT_LOST`.

**Topic**, as agreed with `Dima-Kunyov` on 2026-12-15 and 2026-12-20: the state and `header.stamp`, nothing else.
It is published on every change and periodically.

| State | Meaning |
| --- | --- |
| `UNKNOWN` | No real measurement yet, or no fresh one; after the start also when the fingers are neither fully open nor fully closed, until a `Release` |
| `EMPTY` | No object: after `Release` or a failed `Grip`, and after the start when the fingers are fully open or fully closed |
| `HOLDING` | `Grip` succeeded and the fingers still hold the object |
| `PART_LOST` | The object was held and is gone; stays until the next `Grip` or `Release` |

`header.stamp` is the time of the measurement; an old measurement is never published with a new stamp.
In Isaac Sim the source is the finger gap in `joint_states`; the gripper backend has to keep the stamp of that message, which it drops today.

**Together with the AI team:** their client treats an unknown outcome code as an unconfirmed stop and blocks.
It must know `OBJECT_LOST` before they switch to a server that sends it.

### Held object in the planning scene

After a successful `Grip` the server attaches the object to the gripper, so that MoveIt plans around it; `Release` or the loss of the object detaches it.
The shape is a collision box, which comes with two new fields of the `Grip` goal:

```text
geometry_msgs/PoseStamped object_pose   # centre of the box
geometry_msgs/Vector3 object_size       # all zeros: nothing is attached
```

Perception measures the box (`object_proxy_pose` and `object_proxy_size` in `SceneGeometry`), and the behaviour tree passes it on.
`width_m` stays: it is the width where the fingers close, not the size of the object.

**Finding and idea by Claude, not seen in a run yet:** right after `Grip` the box still touches the table, so MoveIt may report a collision and refuse to plan the lift.
If that happens, shift the whole box up by a parameter, about 10 mm, while it is attached.
Do not build this before the problem shows up.

## Open

| Question | Today |
| --- | --- |
| Whether `Grip` fails when the fingers stop at another width than `width_m` | Any stop above `empty_gap_m` is `SUCCESS`; the tolerance needs a measurement in Isaac Sim |
| Other new outcome codes and result fields | Added when a caller needs to react differently |
| What "safe to drive" means: a transport pose, a held object or both | Not finally decided; it blocks nothing |
| Slower motion while holding, contract tests on mock hardware, another IK solver, the selection cost formula | Not discussed |

## Backlog: the real arm

Nothing here starts before the demo: the gripper on the real WSG 50, a check of plans against the driver's rules, readiness, the first lab trial, and force (FTM 75).
`Tomas-Jurov`'s C++ driver will replace the current one but is not published, so its limits and control modes are not worth designing for yet.

## Dropped

| Feature | Why |
| --- | --- |
| `Pick` and `Place` actions | The AI team composes them from the three actions |
| `plan_only` | Contradicts the behaviour we build |
| Maximum observation age | Contradicts the behaviour we build |
| Test against the validation code of the current driver | That driver is about to be replaced |
| Relative `LIN` moves | `LIN` to a pose is enough: the caller approaches from the pregrasp and retracts back to it; an offset is a pose in the `gripper_tcp` frame |
| Faster cancel | Not a real problem |
| Feedback, the failed step in the result | Nobody reads them (2026-11-21) |
| Active action, fault flag, last outcome and finger gap in the holding topic | The behaviour tree does not need them (2026-12-15) |

[consolidation]: ../manipulation_interface_consolidation.md
