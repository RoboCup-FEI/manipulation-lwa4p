# Manipulation interface: decisions

What is decided about the contract of the manipulation skill server, and what is still open.

- Fields and codes: the files of [`manipulation_interfaces`](../src/manipulation_interfaces/README.md), with the pick sequence in its README.
- How the server does it: [architecture](manipulation_skill_server/architecture.md), [GoToPosition](manipulation_skill_server/go_to_position.md), [Grip and Release](manipulation_skill_server/grip_release.md).
- What is built next: [roadmap](manipulation_skill_server/v2_roadmap.md).

## Who owns what

| Team | Owns |
| --- | --- |
| Manipulation | The three actions, motion planning, the MoveIt planning scene, grasp evidence, the holding state, outcome codes |
| BehaviorTree.CPP middleman (AI team) | Task order, behaviour trees, recovery after a failure |
| Perception (AI team) | Observations, grasp candidates, the size and pose of the object |
| Navigation | Base motion; the base stands still while the arm moves |

## Decisions

- Inside manipulation: `dmitriiognev` and `yomvol` decide.
- Between teams, on integration and the project: the team leads decide, today `dmitriiognev` (manipulation) and `Pivoriy` (AI).

The older a decision, the less it weighs: any of them can be challenged, the oldest first.

| ID | Topic | Decision | Agreed |
| --- | --- | --- | --- |
| D01 | Scope | Three actions: `GoToPosition`, `Grip`, `Release`. No `Pick` or `Place`: AI composes them. No action grips, releases, lifts or retreats on its own. `Wipe`, `PushPullMode` and other skills are outside v1. | `dmitriiognev`, 2026-11-20 |
| D02 | Goal and selection | Candidates or a `named_target`, exactly one. The best feasible plan within one shared time budget wins, by motion cost and candidate quality. Profiles `PTP` and `LIN`, no blending, no `plan_only`. | `dmitriiognev`, 2026-11-20, 2026-12-20 |
| D03 | Frames and time | Candidates in any TF frame, transformed at their stamp, which is the capture time. Planning in `world`. No maximum observation age. | age: `dmitriiognev`, 2026-12-20; the rest as built |
| D04 | Admission, errors, cancel | One worker, no queue; a busy server aborts the goal with `BUSY`. A result arrives only after the joints stopped. If the server cannot confirm that, the goal ends with `INTERNAL_ERROR`, and so does every later goal until a restart. After a cancel or a failure the server starts no motion of its own. | worker and `BUSY`: `dmitriiognev`, 2026-11-14; the rest as built |
| D05 | Motions of a pick | AI sends `PTP` to the pregrasp, `LIN` to the grasp, `LIN` back to the pregrasp as the lift, then `PTP` towards the place. No relative `LIN`. | `dmitriiognev`, 2026-12-20 |
| D06 | Held object | A collision box, attached by the server after `Grip`, detached by `Release` or when the object is lost. Perception measures it, AI passes it in the new `Grip` fields `object_pose` and `object_size`. Manipulation also manages the rest of the planning scene: the launch files load the fixed obstacles of each world, not the skill server. | `dmitriiognev`, 2026-12-20 |
| D07 | Application architecture | ROS layer, ROS-free logic, one worker, backends behind interfaces. MTC plans only inside `GoToPosition`. | `dmitriiognev`, 2026-11-20 |
| D08 | Holding state, the part of the navigation handshake that the server provides | A periodic topic with the state and the time of the measurement. If the object is lost during a `GoToPosition` goal, the server stops the arm and ends the goal with `OBJECT_LOST`. | topic: `dmitriiognev`, `Dima-Kunyov`, 2026-12-15, 2026-12-20; stop: `dmitriiognev`, 2026-12-20 |
| D09 | Gripper | Every backend serves one `GripperCommand` action, in Isaac Sim through an adapter, and the server has one gripper backend for it. What a gripper cannot do is ignored and logged, as the grip force in Isaac Sim. | `dmitriiognev`, 2026-12-20 |
| D10 | Force | No force behaviour in v1 apart from the grip force. | `dmitriiognev`, 2026-11-15 |

Widths are fingertip gaps in metres; callers never apply the finger offset of the hardware.
Outcome codes are added when a caller needs to react differently; there is no final list.
The message is for people and logs.

## Open

| ID | Question |
| --- | --- |
| D02 | A common scale of `quality` across perception producers; the cost formula is a placeholder until then. |
| D10 | After v1: which force is limited during a motion (total, along the tool axis, or along an axis from the goal). Isaac Sim can give forces in newtons without a calibration matrix; the real sensor needs a confirmed one. Force also needs a tare before each approach and slow motion only. |
