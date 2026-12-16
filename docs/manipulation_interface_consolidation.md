# Manipulation Interface Consolidation

- Status: v1 scope, the three actions, candidate selection, motion profiles, the busy worker and the ROS `BUSY` response are agreed by Dmitrii; the v1 interface in `manipulation_interfaces` implements them; the failure enumeration and the remaining details are drafts.
- Started: 2026-11-14; rewritten 2026-12-16 to match the decisions of 2026-11-15 and 2026-11-20 and the v1 interface.
- Review: not yet reviewed jointly or agreed with AI, perception and navigation.
- Target: the first contract of the manipulation skill server on ROS 2 Jazzy.

## 1. Purpose and labels

This document records the public contract of the manipulation skill server: skill semantics, input data, results, cancellation and backend requirements.
It states behaviour, not implementation; the message definitions in `manipulation_interfaces` are the normative field list.
Dmitrii makes the key manipulation design decisions; cross-team agreements are recorded explicitly.

| Label | Meaning |
| --- | --- |
| Recorded | Present in an identified source; scope and source authority still matter. |
| Agreed | Resolved, with date and participants. |
| Implemented | Defined by the v1 interface and server without a recorded decision; open to team review. |
| Proposed | Recommended for discussion; not a decision. |
| Open | Needs a decision or missing evidence. |

## 2. Sources

Links to other RoboCup-FEI repositories point to the commits reviewed on 2026-11-14; some are visible only to organization members.
Meeting notes and Dmitrii's architecture sketch are not published; ask Dmitrii for the sketch.

| ID | Source | What it contributes |
| --- | --- | --- |
| S1 | Lead meeting, 26.10 (internal notes) | Early `Pick`, `Place`, `Handover`, movement and force requirements; monitoring and explicit failures. |
| S2 | Lead meeting, 02.11 (internal notes) | Baseline: `GoToPosition`, `Grip`, force-triggered `Release`, `Wipe`, `PushPullMode`. |
| S3 | Dmitrii's architecture sketch (not published) | ROS boundary, application layer, busy worker, adapters, MTC integration. |
| S4 | [Viktor's implementation proposal, 01.11](manipulation_implementation_proposal.md) | Failure propagation, `BUSY`, simulation gripper adapter, draft failure taxonomy (§7). |
| S5 | AI/HMI architecture description (internal) | AI executive between VLM, perception and ROS actions; task-level recovery. |
| S6 | [Middleman prototype](https://github.com/RoboCup-FEI/robocup-ai-hmi-middleman/blob/33fae861e3ab2959ed8adc32e555e505c5f659c8/README.md) and [BT nodes](https://github.com/RoboCup-FEI/robocup-ai-hmi-middleman/blob/33fae861e3ab2959ed8adc32e555e505c5f659c8/src/ai_hmi_bt/src/nodes.cpp) | Local manipulation stubs; no manipulation action client yet. |
| S7 | [VLM simulation executor](https://github.com/RoboCup-FEI/vlm-simulation/blob/9e5b4c0d6f88349ae5f008c5976240fce6dac418/src/vlm_simulation/execution.py) | AI `grip` performs a pick; AI `release` performs a placement. |
| S8 | [Perception architecture](https://github.com/RoboCup-FEI/perception/blob/3ccebbb0a0614348785c5d4e7c58507ddb6288a4/docs/ARCHITECTURE.md), [ROS acquisition](https://github.com/RoboCup-FEI/perception/blob/3ccebbb0a0614348785c5d4e7c58507ddb6288a4/ROS.md), [export code](https://github.com/RoboCup-FEI/perception/blob/3ccebbb0a0614348785c5d4e7c58507ddb6288a4/results.py) | Ranked TCP candidates, pregrasps, openings, capture time, frame and TCP conventions. |
| S9 | Navigation analysis, 26.10 (internal) | Safe-to-drive handshake, load information, placement and handover completion. |
| S10 | [Repository rules](../AGENTS.md) and Tomas's driver | Backend behaviour, driver limits, model ownership, missing FTM calibration; the decisions of 2026-11-15 and 2026-11-20. |

## 3. Agreed v1 scope

**Agreed by Dmitrii, 2026-11-14 and 2026-11-20:** v1 exposes exactly three actions: `GoToPosition`, `Grip` and `Release`.
There are no `Pick` or `Place` actions; AI composes picking and placement from the three, with sequencing and error handling between calls.
The separate named-pose action of 2026-11-15 is dropped; named poses go through `GoToPosition`.
`Wipe`, `PushPullMode` and other skills are outside v1.

**Agreed by Dmitrii, 2026-11-15 (replaces the 2026-11-14 decision to include force in v1):** v1 has no force behaviour.
Guarded moves, release on contact and force thresholds come after v1 (§10).
The gripper's own grip force is not FTM-based and is part of `Grip`.

| Action | v1 responsibility |
| --- | --- |
| `GoToPosition` | Move the TCP to the best feasible of several candidate poses, or to a named arm pose; end at rest. |
| `Grip` | Close the fingers on an object at the current arm pose and report whether it is held. |
| `Release` | Open the fingers to at least a gap at the current arm pose. |

No action performs an implicit grasp, release, lift, retreat or placement.
AI's S7 `grip` and `release` are compositions of these actions, not aliases for them (D05).

## 4. Recorded project constraints

The repository is Jazzy only; Tomas owns the driver, the model, the MoveIt configuration and his Gazebo simulation, and the team adds separate packages.
Our launch files enable what the server needs (such as `ExecuteTaskSolutionCapability`) without editing Tomas's files.

AI owns task orchestration, recovery and the behaviour trees; perception owns observations and grasp proposals; navigation owns base motion; manipulation owns the skills, motion planning, grasp evidence and failure reporting.

Tomas's public arm driver accepts `FollowJointTrajectory` only and rejects trajectories that break its speed, limit-margin and start-tolerance checks.
Plans respect these limits on every backend, since the simulators accept what the robot rejects.
Another control mode needs a decision with Tomas.

The model's `gripper_tcp` lies 15 mm above the fingertips; the pad-centre question and a 10 mm tool-length discrepancy are open with Tomas.
Consumers use the current TF and model.

## 5. Architecture

**Agreed by Dmitrii, 2026-11-14:** Dmitrii's architecture sketch (S3) with its busy worker policy, with MoveIt and MTC for planning.

| Layer | Responsibility |
| --- | --- |
| ROS adapter | The three action servers; goal, result and cancel handling. |
| Application | Goal validation, candidate selection and outcome mapping, without the ROS runtime; it uses the interface message types (S10). |
| Worker | One worker for all three actions (§8). |
| Backends | MoveIt/MTC planning and execution, gripper control; one implementation per gripper or simulator behind a shared interface. |

**Agreed by Dmitrii, 2026-11-20:** MTC plans only inside `GoToPosition`.
MTC cannot check a future picking sequence, because the grip and the following motions arrive as separate goals.
Low-level errors are converted to the outcome codes (§9) in one place per backend.

## 6. GoToPosition

### Goal

**Agreed by Dmitrii, 2026-11-20:** a goal holds either TCP-pose candidates or a `named_target`, exactly one of them; otherwise `INVALID_GOAL`.
A named target is a joint-space pose in the server's configuration, referred to only by name; Tomas's SRDF states stay unchanged.

**Agreed by Dmitrii, 2026-11-20:** the profiles are `PTP` (joint-space motion) and `LIN` (straight TCP line, the whole line or a failure).
A named target allows only `PTP`.
There is no blending: every goal ends at rest.

**Implemented:** a candidate carries a non-empty `id`, unique within the goal, a stamped TCP pose and a `quality`.

- The pose is that of the server's TCP frame, in any TF frame; `header.frame_id` is required.
- The server transforms it at `header.stamp`, so a perception producer stamps it with the image capture time; a zero stamp means the latest transform.
- The orientation is a required unit quaternion; v1 cannot express an unknown orientation.
- `quality` is higher-is-better; NaN means no estimate.

A candidate TCP pose is not an object pose; collision geometry of objects is a separate input (D06).

### Selection

**Agreed by Dmitrii, 2026-11-14:** the server plans to the candidates within one shared search-time budget and moves to the best feasible plan found, not to the first.
The cost combines motion convenience with perception quality; a plan that is incomplete, in collision or outside limits is never a candidate for ranking.
The result is the best plan found within the budget, not a global optimum.

**Implemented:**

- Selection cost = `w_motion × motion cost − w_quality × quality`; the lowest wins; the weights and the budget are server parameters.
- The motion cost is the joint-space path length; a NaN quality counts as 0.
- After a failed motion the server does not try another candidate; retries and new observations belong to AI.
- The result reports `selected_candidate_id`, empty for a named target and when no plan was chosen.

**Open:** the normalization of quality across perception producers, whether GUI `selected_id` restricts or only prefers, and whether a pregrasp is a separate `GoToPosition` goal composed by AI or a server profile.

### Frames and observation validity

**Recorded (S10):** manipulation plans in `world`, the arm base; the mobile base stays still during execution.

**Open (D03, D08):** maximum observation age, invalidation of observations after base motion, and the base-motion interlock with navigation.

## 7. Grip and Release

**Implemented:** both act at the current arm pose and never move the arm.
Widths are fingertip gaps in metres; the conversion to hardware jaw width belongs to the gripper backend alone, so callers never apply the finger offset.

`Grip` goal: `width_m`, the expected object width (for example perception's contact span), and `max_force_n`, the grip force, 0 for the configured default.

- Width and force outside the configured gripper range: `INVALID_GOAL`.
- Fingers already narrower than `width_m`: no motion, `GRIP_FAILED`; open them with `Release` first.
- `SUCCESS`: the fingers stopped on an object and keep holding it until the next gripper command.
- `GRIP_FAILED`: the fingers closed without stopping on an object.

`Release` goal: `width_m`, the minimum gap (for example perception's opening before an approach), 0 for the configured open width.

- `Release` never closes the fingers; fingers already as wide or wider end with `SUCCESS`.
- Use it to let go of an object and to open the fingers before an approach.

**Agreed by Dmitrii, 2026-11-20:** `Grip` reports grasp evidence and the server monitors holding; attaching and detaching the held object in the planning scene belongs to the server.
**Open:** holding monitoring between goals, the attached-object geometry and the status that exposes object loss (§9) are not in v1 yet.
Ownership of the world objects in the planning scene is open (D06).

## 8. Admission, results and cancellation

**Agreed by Dmitrii, 2026-11-14:** one worker serves all three actions, without a queue.

- A goal that arrives while the worker is busy is accepted and immediately ends with status `ABORTED` and outcome `BUSY`.
  It never runs, and it does not affect the running goal.
- The worker is reserved before the goal starts, so two concurrent goals cannot both run.

**Implemented:**

- Every goal is accepted at the ROS level and ends with a result carrying an `Outcome`; an invalid goal ends with `INVALID_GOAL` without motion.
- The worker is free before the result is delivered, so a caller may send its next goal as soon as it has the result.
- When the server cannot tell the robot's state (an internal error, or a stop it cannot confirm), the goal ends with `INTERNAL_ERROR`.
  Every later goal then ends with `INTERNAL_ERROR` without motion, until a person restarts the server.
- A result carries the outcome code and a readable message; `GoToPosition` also carries the selected candidate.
  There is no feedback in v1.

A cancel request stops planning, or stops the arm or the fingers where they are.
The result follows only after the controller reports the stop; a cancel acknowledgement alone is not proof of standstill.
The server starts no retreat, opening or other recovery motion, after a cancel or after a failed grasp.

**Open:** whether results should also report the failing step, the raw backend error, whether motion occurred and the holding state; a `plan_only` mode; the real-robot stop time, which needs a measurement.

## 9. Outcome codes and status

**Recorded (S10):** the failure enumeration starts as a simplified draft of S4 §7 and is settled at a team meeting; it keeps only codes that lead to a different reaction by the caller.

**Implemented (draft values):**

| Code | Meaning | Motion |
| --- | --- | --- |
| `SUCCESS` (0) | The action reached its goal. | as requested |
| `CANCELED` (1) | The caller cancelled; the joints stopped where they were. | partial |
| `INVALID_GOAL` (10) | The goal breaks the action's rules; do not retry it unchanged. | none |
| `BUSY` (12) | Another goal is running; this one never ran. | none |
| `PLANNING_FAILED` (20) | No feasible plan to any candidate or the named target within the budget, including missing transforms. | none |
| `GRIP_FAILED` (30) | `Grip` only: no evidence of an object between the fingers. | possibly |
| `EXECUTION_FAILED` (40) | The arm or the gripper failed during execution; it stopped on the way. | partial |
| `INTERNAL_ERROR` (59) | The server is in an uncertain state and refuses every goal until restarted. | unknown |

The action status agrees with the code: `SUCCEEDED` with `SUCCESS`, `CANCELED` with `CANCELED` after the caller's cancel request, `ABORTED` otherwise.
AI reads the code from the result of an aborted goal; the message is for people and logs, never for recovery decisions.
A planning failure does not claim that a target is unreachable.
Client-side failures (no server, client timeout) stay distinguishable from server outcomes; after a client timeout the adapter resolves cancellation before the next physical attempt.

**Open:** distinct codes for stale observations, missing hardware readiness and unsupported capabilities; a continuous status topic with the active skill, backend health, holding evidence and last outcome, so that object and backend loss are visible between goals; a stale or unknown status never grants base motion.

## 10. Force and backends

### Force after v1

Force behaviour returns after v1.
It needs the FTM calibration matrix (missing in `ftm.yaml`), a tare before each approach and motion with the slow profile only; raw FTM magnitude never stands in for newtons.

**Open (D10):** for a force limit during `GoToPosition`, three monitored quantities were documented on 2026-11-14 without a choice: the magnitude of the external force over XYZ, its component along the TCP Z / approach axis, or its component along an axis given in the goal.
Release on an external pull, continuous force regulation (`Wipe`) and admittance with Tomas's driver are later questions too.

### Backends

**Recorded (S10):** the same contract holds on the real robot, mock hardware, Tomas's Gazebo and the team's Isaac Sim.
The gripper controllers differ per backend, so each gets its own gripper backend.
Skills talk to MoveIt, MTC, joint states, TF and the gripper abstraction, never to `controller_manager` or simulator services.

**Implemented:** the Isaac Sim gripper is a position-controlled joint and cannot set a grip force; it closes anyway and logs that the force is not applied.
Mock success cannot show physical grasping.
**Open (D09):** whether a backend that cannot apply a requested capability should fail with a defined outcome instead, how backends advertise capabilities, and the work split between Dmitrii and Viktor.

## 11. Navigation coordination

S9 asks for a handshake before driving: the arm is in a validated transport pose and any required payload is held.
An idle arm is not necessarily safe to drive.
Load information, placement and handover completion, the routing of these events through AI or directly, and the response to object loss during transport need agreement with navigation (D08).

## 12. Decision register

| ID | Decision | Resolution |
| --- | --- | --- |
| D01 | v1 scope | Agreed — Dmitrii, 2026-11-14, 2026-11-20: `GoToPosition`, `Grip`, `Release`; no `Pick`/`Place`; no named-pose action. |
| D02 | Movement goal and selection | Agreed — Dmitrii, 2026-11-14, 2026-11-20: candidates or a named target, exactly one; best feasible plan within one shared budget, combining motion cost and quality; `PTP` and `LIN`, no blending. Quality normalization open. |
| D03 | Frame, TCP and capture time | Implemented: candidates in any TF frame, transformed at their stamp; planning in `world`. Observation age and the TCP reference with Tomas open. |
| D04 | Admission, errors, cancel | Agreed — Dmitrii, 2026-11-14: one worker, no queue, `BUSY` through an accepted, aborted goal. Implemented: every goal accepted, fault latch with `INTERNAL_ERROR`, confirmed stops. Draft codes to be settled at a team meeting. |
| D05 | AI mapping of `grip`/`release` | Open. |
| D06 | Perception and scene data | Open: one semantic output for all perception producers, object and support geometry, scene ownership. |
| D07 | Application architecture | Agreed — Dmitrii, 2026-11-14: S3 layers with MoveIt/MTC; AI composes picking and placement. |
| D08 | Navigation handshake | Open. |
| D09 | Backend contract | Open: unsupported capabilities, capability advertisement, work split. |
| D10 | Force behaviour | Agreed — Dmitrii, 2026-11-15: none in v1 apart from the grip force. The force-limit interpretation after v1 is open. |
| D11 | Additional skills | Agreed — Dmitrii, 2026-11-14, 2026-11-20: outside v1; named poses go through `GoToPosition`. |

## 13. Evidence needed before acceptance

These are planned checks, not completed results:

- A client builds against `manipulation_interfaces` without MoveIt or a simulator.
- Success, invalid goals, `BUSY`, aborts, cancel and client timeout yield the agreed outcome and status.
- Concurrent goals of any two actions cannot both run; a busy goal reaches AI as `ABORTED` with `BUSY` while the running goal continues.
- `GoToPosition` selects by the agreed cost among complete, valid plans within the shared budget and performs no implicit grip, release or lift.
- A wrist-camera candidate stays geometrically correct after wrist motion, using its capture-time stamp.
- `Grip` distinguishes an empty grasp from holding before AI requests a lift; object loss is visible between goals.
- Every backend implements the semantics or reports a missing capability explicitly.
- A real-robot trial, with a person at the E-stop, measures stop behaviour and validates grasp evidence within the existing limits.
