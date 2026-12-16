# v2 roadmap

- Status: proposal for team review; nothing here is decided.
- Date: 2026-12-16.
- Compares v1 (this package, `manipulation_interfaces`, `lwa4p_bringup`) with the [architecture diagram][arch] and the [implementation proposal][proposal].
  Where they differ from the [consolidation][consolidation] or the decisions in [AGENTS.md §10][agents], those win (AGENTS.md §10), so some features of the proposal are dropped, not postponed (§4).

## 1. Labels

| Label | Meaning |
| --- | --- |
| Agreed, not built | A recorded decision asks for it; v1 does not have it. |
| Proposed | Recommended here; needs a decision before work starts. |
| Blocked | Needs something outside this team first. |
| Dropped | Replaced by a later decision; not in v2 unless the decision is reopened. |

## 2. v1 against the target

`[x]` done, `[~]` partial, `[ ]` missing, `[-]` dropped.

```text
INTERFACE                                                  v1
---------------------------------------------------------  ------------------------------------
Pick, Place                                                [-] AI composes them (D01)
MoveToNamed, MoveToPose, SetGripper                        [x] GoToPosition, Grip, Release
Every goal accepted, one outcome, BUSY, status = outcome   [x]
Outcome codes                                              [~] 8 draft codes of 21 proposed
Result: failed step, object_held, arm_moved                [ ] open (consolidation §8)
plan_only, speed_scale, feedback                           [ ]
/manipulation/status (held object, safe_to_drive, FAULT)   [ ] open (consolidation §9)
LoadScene, UpdateObjects                                   [ ] open (D06)

SKILL SERVER
---------------------------------------------------------  ------------------------------------
validate -> plan -> execute -> report                      [x]
plan: candidates in one budget, best plan, PTP and LIN     [x]
check: trajectory sanity (points, time)                    [x]
check: the real driver's rules (trajectory guard)          [ ]
verify: grasp evidence                                     [~] stall above empty gap; width not checked
attach / detach the held object                            [ ] agreed 2026-11-20
hold monitor, object loss between goals                    [ ] agreed, details open
failure mapping in one place                               [x] per backend
plan segmenter, MTC over a whole pick                      [-] MTC only inside GoToPosition
recovery motions (reverse approach, auto open)             [-] consolidation §8

BACKENDS
---------------------------------------------------------  ------------------------------------
arm: mock, Gazebo, Isaac                                   [x]
arm: real                                                  [~] launch ready, never run
gripper: Isaac (JointTrajectoryController)                 [x]
gripper: real WSG 50, mock (GripperCommand)                [ ] EXECUTION_FAILED today
hardware health (driver diagnose)                          [ ]
force/torque (FTM 75)                                      [ ] after v1 (D10)
```

## 3. Proposed v2 scope

The work splits into three groups, in this order:

```text
A  real robot     GripperCommand backend --> trajectory guard --> readiness --> lab trial
B  holding        attach/detach --> hold monitor --> status topic
C  callers        outcome codes v2, result fields, plan_only, holding speed, observation age, tests
-- later         force (D10), relative LIN, IK retest, faster cancel
```

v2 is done when a pick-and-place sequence that AI composes from the three actions runs on the real arm, and object loss is visible to AI between goals.

### A. Real robot

| # | Feature | Label | Why | Depends on |
| --- | --- | --- | --- | --- |
| A1 | `GripperBackend` on `GripperCommand`, for `gripper_node` and mock `GripperActionController` | Agreed, not built | `Grip` and `Release` fail on the real arm and on mock hardware today ([limits][gripper]) | Tomas's new driver, if it changes `gripper_node`; D09 |
| A2 | Trajectory guard: reject a plan that breaks the driver's rules, before it moves | Proposed | The simulators accept what the robot rejects ([AGENTS.md §7][agents], [proposal §11][proposal]) | Limits from parameters, so the new driver's limits need no code change |
| A3 | Readiness: refuse goals until `move_group` has joint states and the gripper gap is known | Proposed | Closes the startup window ([limit][architecture]) | A code for it (C1) |
| A4 | First real-arm trial with a person at the E-stop | Agreed, not built | Measures stop time and grasp evidence (consolidation §13) | A1, A2 |

The guard checks every segment against the driver's rules from [AGENTS.md §7][agents]:

```text
for each motion segment of the chosen plan:
    joint speed between points   <= 1.05 x driver speed limit (30 deg/s today)
    every point                  >= 3 deg from the drive limits
    first point                  <= 2 deg from the measured position
    time                         strictly increasing
    joint acceleration           <= MoveIt limit (0.4 rad/s^2) + margin
fail --> no motion, SAFETY_CHECK_FAILED (or PLANNING_FAILED until C1)
```

It belongs in `MtcMotionBackend` next to `find_trajectory_error()`, since the core never sees trajectories: a plan that fails it is skipped for the next cheapest one.

A2 must not raise any limit (AGENTS.md §7, §9).
The drive-limit margin cannot go into Tomas's `joint_limits.yaml` in `devel`; the guard, or a parameter override from `lwa4p_bringup`, holds it.

### B. Holding

| # | Feature | Label | Why | Depends on |
| --- | --- | --- | --- | --- |
| B1 | Attach the object to the gripper after `Grip` `SUCCESS`, detach it on `Release` | Agreed, not built (2026-11-20) | Plans after a grip must not let the held object hit the scene | Object geometry (D06); placeholder: a box of `width_m` between the fingers |
| B2 | Hold monitor: watch the gap while an object is held, also between goals | Agreed; details open | A dropped object must reach AI, even while the base drives ([proposal §7.5][proposal]) | Dmitrii: worker and admission policy |
| B3 | Status topic: active action, faulted, held object and gap, last outcome | Open (consolidation §9) | AI guards carrying with it; navigation's `safe_to_drive` comes from it | D08 for `safe_to_drive`; B2 |
| B4 | Grasp width check: held gap within a tolerance of `width_m` | Proposed | Tells a wrong object from the expected one ([proposal §9.2][proposal]) | Real WSG behaviour (A4) |

```text
Grip SUCCESS ---> attach object ---> hold monitor on ---+
                                                        |  gap leaves held width
Release      ---> detach object ---> hold monitor off   |  (debounced)
                                                        v
                                     detach, status: OBJECT_LOST
                                     (during a goal: stop, outcome OBJECT_LOST)
```

### C. Callers

| # | Feature | Label | Why | Depends on |
| --- | --- | --- | --- | --- |
| C1 | Outcome codes v2 | Open (team meeting) | Only codes that change AI's reaction ([proposal §7.2][proposal]); candidates below | AI team |
| C2 | Result fields `object_held`, `arm_moved`, failed step | Open (consolidation §8) | AI needs no second call to learn the state | C1 |
| C3 | `plan_only` for `GoToPosition` | Open (consolidation §8) | Navigation and AI test reach from a base pose without motion | Navigation (D08) |
| C4 | Lower speed while an object is held | Proposed | Fragile medical objects; the proposal used 0.25 against 0.5 | Only lowers limits |
| C5 | Maximum observation age for candidates | Open (D03) | A stale pose after base motion | Navigation (D08) |
| C6 | Contract tests on mock hardware with `launch_testing`, one per outcome | Proposed | v1 tests the core with fakes only; execution is checked by hand | Failure injection on mock |
| C7 | Driver agreement test: run planned trajectories through the driver's own checks | Proposed | Keeps A2 equal to the driver ([proposal §14][proposal]) | Tomas's driver code |

Candidate codes for C1, each with a different caller reaction:

| Code | Reaction | Needs |
| --- | --- | --- |
| `TARGET_UNREACHABLE` / `NO_PATH` instead of `PLANNING_FAILED` | Move the base / re-perceive | MTC stage counters: IK found or not |
| `OBJECT_LOST` | Re-perceive, check the floor | B2 |
| `HARDWARE_NOT_READY` | A person starts the robot | A3 |
| `HARDWARE_FAULT` | Stop the task | Driver health probe; wait for the new driver |
| `SAFETY_CHECK_FAILED` | Report a configuration bug | A2 |
| `STALE_OBSERVATION` | Re-perceive | C5 |
| `UNSUPPORTED` | Use another backend or skip | D09 |

### Later

| Feature | Label | Blocked by |
| --- | --- | --- |
| Force behaviour: guarded moves, release on contact, force limits | Agreed for after v1 (D10) | FTM calibration matrix, tare before each approach, slow profile, the choice of monitored quantity |
| Relative `LIN` (approach, lift) without AI computing poses | Open (consolidation §6, pregrasp) | Dmitrii, AI |
| Feedback during a goal | Proposed | Nothing; low value while goals are short |
| IK at the wrist singularity: retest `pick_ik` and TRAC-IK | Proposed | Design rule 7 keeps KDL; needs a team decision |
| Cancel during interpolation and `CartesianPath` | Proposed | Planner calls cannot be interrupted ([limits][go]) |
| Selection cost formula, quality normalization | Open (D02) | Perception producers |
| Scene services (`LoadScene`, `UpdateObjects`) | Open (D06) | Scene ownership; not the skill server (design rule 4) |

## 4. Not in v2

| Feature of the proposal | Why not |
| --- | --- |
| `Pick` and `Place` actions, MTC over a whole pick, the plan segmenter | v1 has three actions and MTC plans only inside `GoToPosition` (D01, 2026-11-20) |
| Recovery motions by the server (reverse approach, open after an empty grasp) | The server starts no recovery motion; AI decides (consolidation §8) |
| Grasp candidates from object classes and an object table | Perception provides TCP candidates; `bin_pick.py` logic is not ported ([AGENTS.md §10][agents]) |
| Scene manager as the only writer of world objects | Design rule 4: not the skill server |
| Pilz `LIN` | Design rule 7: MTC `CartesianPath` |
| MoveIt Servo, velocity control, `ros2_control` on the real arm, Ruckig | Tomas's driver takes trajectories only ([arch][arch], [AGENTS.md §7][agents]) |

## 5. Decisions needed

| Question | Who | Blocks |
| --- | --- | --- |
| Geometry of the attached object | Dmitrii, perception (D06) | B1 |
| Hold monitoring between goals, and how it fits the worker | Dmitrii | B2, B3 |
| Transport pose and `safe_to_drive` | Navigation (D08) | B3, C3, C5 |
| Outcome codes v2 | Team meeting, AI | C1, C2 |
| Gripper: one backend per gripper in the server, or a `GripperCommand` adapter in simulation (`manipulation_sim`) | Dmitrii, Viktor (D09) | A1 |
| Limits and streaming input of the new C++ driver | Tomas | A2, A4 |
| Pregrasp: AI composes it, or a relative `LIN` | Dmitrii, AI | Relative `LIN` |

[arch]: ../../../docs/manipulation_architecture.txt
[proposal]: ../../../docs/manipulation_implementation_proposal.md
[consolidation]: ../../../docs/manipulation_interface_consolidation.md
[agents]: ../../../AGENTS.md
[architecture]: architecture.md#known-limit-startup-window
[go]: go_to_position.md#known-limits
[gripper]: grip_release.md#known-limits
