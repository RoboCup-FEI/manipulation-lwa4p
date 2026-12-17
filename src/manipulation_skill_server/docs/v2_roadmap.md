# v2 roadmap

- Status: proposal for team review; nothing here is decided.
- Date: 2026-12-17.
- Compares v1 (this package, `manipulation_interfaces`, `lwa4p_bringup`) with the [architecture diagram][arch] and the [implementation proposal][proposal].
- Where those two documents differ from the [consolidation][consolidation] or the decisions in [AGENTS.md §10][agents], the later decisions win (AGENTS.md §10).
  So some features of the proposal are dropped, not postponed (§4).

## 1. How to read this

| Label | Meaning |
| --- | --- |
| Agreed, not built | A recorded decision asks for it; v1 does not have it. |
| Proposed | Recommended here; needs a decision before work starts. |
| Open | Named as an open question in the consolidation; needs a decision. |
| Blocked | Needs something outside this team first. |
| Dropped | Replaced by a later decision; not in v2 unless the decision is reopened. |

`D01` … `D11` are the decision IDs of the consolidation's [decision register][register], for example D06 "perception and scene data" or D09 "backend contract".
"§" numbers refer to the document linked next to them.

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

What the less obvious lines mean:

- **status = outcome:** the ROS goal status follows the outcome code: `SUCCEEDED` only with `SUCCESS`, `CANCELED` only with `CANCELED`, `ABORTED` otherwise.
- **8 draft codes of 21 proposed:** v1's `Outcome.msg` has 8 codes; the proposal's draft (§7.2) has 21, two of them for the client side only.
  The consolidation keeps only codes that change what the caller does, so v2 adds a few, not all (C1).
- **Result fields:** the proposal's result also says which step failed, whether an object is still held and whether the arm moved; v1 has only the code, a message and the selected candidate.
- **plan_only, speed_scale, feedback:** a goal that plans without moving, a goal-level speed factor, and progress messages during a goal.
- **/manipulation/status:** a topic that always shows the server state, also between goals.
- **LoadScene, UpdateObjects:** services that load the static obstacles of a location and add or remove objects in the planning scene.
- **trajectory sanity:** v1 skips plans with no points or broken timestamps (`find_trajectory_error()`); it does not check the real driver's rules.
- **grasp evidence:** v1 reports `SUCCESS` when the fingers stop above 3 mm, whatever the object's width.
- **failure mapping per backend:** each backend turns its own low-level errors into outcome codes; the proposal had one central mapping module.
- **plan segmenter:** the proposal planned a whole pick with MTC and cut the plan at gripper events; v1 plans only single arm motions.
- **hardware health:** after a failed motion, the proposal asked the driver's `~/diagnose` service whether a drive tripped, to tell a hardware fault from a plain failure.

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

#### A1. Gripper backend on `GripperCommand`

- **Label:** agreed, not built.
- **What:** a second `GripperBackend` that talks to a `control_msgs/GripperCommand` action instead of a `JointTrajectoryController`.
  Tomas's `gripper_node` serves that action for the real WSG 50, and `GripperActionController` serves it on mock hardware, so one backend covers both.
  `close()` sends the target gap with the force as `max_effort`; the result's `stalled` and `position` say whether and where the fingers stopped on an object.
- **Why:** v1's only gripper backend drives Isaac's trajectory controller, so `Grip` and `Release` end with `EXECUTION_FAILED` on the real arm and on mock hardware ([limits][gripper]).
- **Depends on:** Tomas's new C++ driver, if it replaces `gripper_node` or its action; and D09, which decides what a backend does with a request it cannot fulfil, such as a force on a gripper without force control.

#### A2. Trajectory guard

- **Label:** proposed.
- **What:** before any motion, check the chosen plan against the rules Tomas's driver applies, and skip a plan that breaks them.
- **Why:** the driver rejects a trajectory that breaks its rules, but the simulators and mock hardware accept it ([AGENTS.md §7][agents]).
  Without the guard, such a plan works in every test and fails only on the robot.

```text
for each motion segment of the chosen plan:
    joint speed between points   <= 1.05 x driver speed limit (30 deg/s today)
    every point                  >= 3 deg from the drive limits
    first point                  <= 2 deg from the measured position
    time                         strictly increasing
    joint acceleration           <= MoveIt limit (0.4 rad/s^2) + margin
fail --> no motion, SAFETY_CHECK_FAILED (or PLANNING_FAILED until C1)
```

- **Where:** in `MtcMotionBackend`, next to `find_trajectory_error()`, because the core never sees trajectories.
  A plan that fails is skipped for the next cheapest, as a plan with a broken trajectory is today.
- **Which rule matters most:** the speed rule mostly catches configuration errors.
  MoveIt plans at most 0.5 rad/s × 0.8 = 0.4 rad/s, below the driver's 30°/s (0.52 rad/s), unless the MoveIt joint limits are not loaded; the proposal saw 0.63 rad/s then (§11).
  The drive-limit margin catches real plans: the URDF allows joint positions the driver refuses.
- **Limits:** the guard only rejects; it never raises a limit (AGENTS.md §7, §9).
  The values come from parameters, so the new driver's limits need no code change.
  The 3° margin cannot go into Tomas's `joint_limits.yaml` in `devel`; the guard holds it, or `lwa4p_bringup` gives the skill server narrower position limits, which affects only our planning.

#### A3. Readiness

- **Label:** proposed.
- **What:** refuse goals with a clear code until `move_group` has the arm's joint states and the gripper gap is known.
- **Why:** right after the start, v1 accepts goals before `move_group` knows where the arm is; such a goal fails with `EXECUTION_FAILED`, which looks like a real fault ([startup window][architecture]).
- **Depends on:** a code such as `HARDWARE_NOT_READY` (C1), so AI can tell "wait" from "failed".

#### A4. First real-arm trial

- **Label:** agreed, not built (consolidation §13 lists it as evidence before acceptance).
- **What:** run the server on the real arm, at low speed, with a person at the E-stop (AGENTS.md §9).
  Suggested order: named targets without load, then TCP candidates, then `Grip` and `Release` on the bench, then a short pick-and-place.
- **Why:** three things are only known on hardware: how long the arm takes to stop after a cancel, what the WSG reports for a held object and for an empty grasp, and whether the driver accepts our plans.
- **Depends on:** A1 for the gripper and A2 for the plans.

### B. Holding

#### B1. Attach and detach the held object

- **Label:** agreed, not built (Dmitrii, 2026-11-20: attaching and detaching belong to the server).
- **What:** after `Grip` ends with `SUCCESS`, add the object to the planning scene as attached to the gripper; on `Release`, detach it.
- **Why:** MoveIt does not know that the gripper carries something.
  Without the attached object, a plan after a grip may swing the object through the table or a shelf.
- **Depends on:** the object's geometry, which `Grip` does not have: its goal holds only `width_m` (D06).
  A placeholder is a box of `width_m` between the fingers, until perception supplies shapes or the goal names an object in the scene.

#### B2. Hold monitor

- **Label:** agreed (the server monitors holding); the details are open.
- **What:** while an object is held, watch the gripper gap; if it closes beyond the held width for longer than a debounce time, the object is lost.

```text
Grip SUCCESS ---> attach object ---> hold monitor on ---+
                                                        |  gap leaves held width
Release      ---> detach object ---> hold monitor off   |  (debounced)
                                                        v
                                     detach, status: OBJECT_LOST
                                     (during a goal: stop, outcome OBJECT_LOST)
```

- **Why:** a dropped object must reach AI, also when no goal runs, for example while the base drives between pick and place ([proposal §7.5][proposal]).
- **Depends on:** Dmitrii, because the monitor runs outside the worker and changes what a running goal does on loss; AGENTS.md §10 asks to consult him before designing worker behaviour.

#### B3. Status topic

- **Label:** open (consolidation §9).
- **What:** a latched topic, so a new subscriber gets the last value at once, with the active action, whether the server is faulted, the held object and its gap, and the last outcome.
- **Why:** a result reaches only the caller of one goal, and only while the goal runs.
  The topic lets AI guard carrying with a condition such as "object still held", and gives navigation a signal for "the arm is safe to drive with".
- **Depends on:** B2 for object loss; D08 for what `safe_to_drive` means, for example a named transport pose.

#### B4. Grasp width check

- **Label:** proposed.
- **What:** `Grip` succeeds only if the fingers stop within a tolerance of the expected `width_m`, not merely above the empty gap.
- **Why:** today any object counts, so gripping the wrong thing, or an object at an edge, reports `SUCCESS` ([proposal §9.2][proposal]).
- **Depends on:** how exactly the real WSG reports the gap with an object, measured in A4; the tolerance comes from that.

### C. Callers

#### C1. Outcome codes v2

- **Label:** open (settled at a team meeting with AI).
- **What:** add codes only where AI would react differently; candidates:

| Code | AI's reaction | Needs |
| --- | --- | --- |
| `TARGET_UNREACHABLE` / `NO_PATH` instead of `PLANNING_FAILED` | Move the base / re-perceive or change the scene | MTC stage counters: whether IK found any arm configuration |
| `OBJECT_LOST` | Re-perceive, check the floor | B2 |
| `HARDWARE_NOT_READY` | Wait, or ask a person to start the robot | A3 |
| `HARDWARE_FAULT` | Stop the task, call a person | Driver health probe; better after the new driver |
| `SAFETY_CHECK_FAILED` | Report a configuration bug; retrying does not help | A2 |
| `STALE_OBSERVATION` | Re-perceive | C5 |
| `UNSUPPORTED` | Use another backend or skip the step | D09 |

- **Note on the split:** if IK finds no arm configuration for any candidate, the target is out of reach and the base must move; if IK succeeds but no collision-free path exists, the scene is the problem.
  MTC counts solutions and failures per stage, so the server can tell the two apart without parsing messages.

#### C2. More result fields

- **Label:** open (consolidation §8).
- **What:** `object_held`, `arm_moved` and the failed step, next to the code.
- **Why:** after a failure or cancel, AI needs the state without a second call: whether it still holds the object, and whether the arm moved, which makes older observations from the wrist camera invalid.
- **Depends on:** C1, since both change the result messages together.

#### C3. `plan_only`

- **Label:** open (consolidation §8).
- **What:** a `GoToPosition` flag that plans and reports the result, including the selected candidate, without moving.
- **Why:** navigation and AI can ask "can the arm reach this from here?" while choosing a base pose, before committing to a motion.
  It is cheap: the server stops before execution.
- **Depends on:** D08, for how navigation would use it.

#### C4. Lower speed while holding

- **Label:** proposed.
- **What:** plan motions slower while an object is held; the proposal used a speed factor of 0.25 instead of 0.5.
- **Why:** medical objects are fragile, and a fast swing can throw an object out of a friction grip.
- **Depends on:** nothing; it only lowers speeds, which AGENTS.md §7 allows.

#### C5. Maximum observation age

- **Label:** open (D03).
- **What:** reject candidates whose stamp is older than a limit, or older than the last base motion.
- **Why:** the server transforms a candidate pose at its stamp.
  That is right while the base stands still, but a pose seen before the base moved is wrong afterwards, and the arm would go to where the object used to be relative to the arm.
- **Depends on:** D08, for how the server learns that the base moved.

#### C6. Contract tests on mock hardware

- **Label:** proposed.
- **What:** `launch_testing` tests that start mock hardware and the server, send real goals, and check every outcome code and goal status.
  A failure-injection switch on mock hardware, such as a controller that aborts, produces the failures that mock hardware never has by itself.
- **Why:** v1 tests the core with fake backends and the MTC backend with a fake `move_group`; real execution is only checked by hand.

#### C7. Driver agreement test

- **Label:** proposed.
- **What:** run trajectories that the server planned through the validation code of Tomas's driver, offline and without hardware, and compare its verdict with the guard's.
- **Why:** it keeps A2 equal to the real driver, including after Tomas changes it ([proposal §14][proposal]).
- **Depends on:** the driver's checks being callable without CAN.

### Later

| Feature | What and why | Blocked by |
| --- | --- | --- |
| Force behaviour | A motion that stops when the FTM 75 feels contact (a guarded approach), and a `Release` that opens when someone pulls the object (a handover). Agreed for after v1 (D10). | The FTM calibration matrix (only raw counts exist today), a tare before each approach, slow motions only, and the choice of monitored force: total, along the tool axis, or along an axis in the goal. |
| Relative `LIN` | A straight move given as an offset, such as "8 cm along the tool axis", for approach and lift. Today AI must compute these poses itself. | Open (consolidation §6): whether a pregrasp is a separate goal that AI composes or a server feature. Dmitrii, AI. |
| Feedback | Progress messages during a goal (planning, moving). | Nothing; little value while goals take seconds. |
| IK retest | KDL fails near the wrist singularity (joint 5 at 0, as in `home`, `work1`, `work2`). `pick_ik` and TRAC-IK have Jazzy binaries and may do better. | Design rule 7 keeps KDL; changing it needs a team decision. |
| Faster cancel | Joint interpolation and `CartesianPath` always run to their end, so a cancel waits for them ([limits][go]). | Nothing; measure the delay first, it is usually short. |
| Selection cost | The current cost formula is a placeholder, and different perception producers rate `quality` on different scales. | D02: a formula and a common quality scale with perception. |
| Scene services | Loading the static obstacles of a location and updating objects, as `LoadScene` and `UpdateObjects` in the proposal. | D06: who owns the world objects. Design rule 4 says not the skill server, so a separate component would do it. |

## 4. Not in v2

| Feature of the proposal | Why not |
| --- | --- |
| `Pick` and `Place` actions, MTC over a whole pick, the plan segmenter | v1 exposes three actions, and AI composes picking and placing from them (D01). MTC plans only single motions inside `GoToPosition` (2026-11-20), so there is no whole-pick plan to cut at gripper events. |
| Recovery motions by the server (reverse the approach, open after an empty grasp) | The server starts no motion on its own after a failure or cancel; AI decides what happens next (consolidation §8). |
| Grasp candidates from object classes and an object table | Perception provides gripper (TCP) poses as candidates; the server does not generate grasps. The logic of Tomas's removed `bin_pick.py` is not ported ([AGENTS.md §10][agents]). |
| Scene manager as the only writer of world objects | Design rule 4: the skill server does not own world objects; it only attaches and detaches the held one (B1). |
| Pilz `LIN` | Design rule 7: straight moves use MTC `CartesianPath`, which also passed the proposal's tests where Pilz failed. |
| MoveIt Servo, velocity control, `ros2_control` on the real arm, Ruckig | Tomas's driver accepts whole trajectories only and samples them at 20 Hz, so streaming control and extra smoothing bring nothing on the real arm ([arch][arch], [AGENTS.md §7][agents]). |

## 5. Decisions needed

| Question | Who | Blocks |
| --- | --- | --- |
| What shape represents the held object in the planning scene, and where it comes from | Dmitrii, perception (D06) | B1 |
| Whether the hold monitor runs between goals, and what a running goal does when the object is lost | Dmitrii | B2, B3 |
| What "safe to drive" means: a transport pose, a held object, both | Navigation (D08) | B3, C3, C5 |
| Which new outcome codes AI wants | Team meeting with AI | C1, C2 |
| One gripper backend per gripper inside the server (v1's way), or a simulation adapter (`manipulation_sim`) that makes every gripper speak `GripperCommand` | Dmitrii, Viktor (D09) | A1 |
| The speed limits and control modes of Tomas's new C++ driver | Tomas | A2, A4 |
| Whether AI composes the pregrasp as its own `GoToPosition`, or the server offers relative `LIN` moves | Dmitrii, AI | Relative `LIN` |

[arch]: ../../../docs/manipulation_architecture.txt
[proposal]: ../../../docs/manipulation_implementation_proposal.md
[consolidation]: ../../../docs/manipulation_interface_consolidation.md
[register]: ../../../docs/manipulation_interface_consolidation.md#12-decision-register
[agents]: ../../../AGENTS.md
[architecture]: architecture.md#known-limit-startup-window
[go]: go_to_position.md#known-limits
[gripper]: grip_release.md#known-limits
