# GoToPosition

How a `go_to_position` goal becomes an arm motion.
The goal fields are in [`manipulation_interfaces`][interfaces]; goals end as described in [Architecture][architecture].

## Flow

The robot-independent part, [`go_to_position()`][core]:

```text
goal
 |
 v
validate -------- broken rule --------------------------> INVALID_GOAL
 |   exactly one of candidates / named_target
 |   profile PTP or LIN; a named target allows only PTP and must be configured
 |   candidates: unique ids, frame set, finite position,
 |               unit quaternion (+-1e-3, then normalized), quality not infinite
 v
plan within go_to_position.planning_budget_s
 |   named_target --> MotionBackend::plan_to_joints(named pose)
 |   candidates   --> MotionBackend::plan_to_candidates(candidates, profile)
 v
cancel requested? ---------------------------------------> CANCELED
no plan?          ---------------------------------------> PLANNING_FAILED, why per candidate
 |
 v
select the plan with the lowest
   motion_cost_weight * motion_cost - quality_weight * quality
   (NaN quality counts as 0; of equal costs the first listed wins)
 |
 v
execute -------------------------------------------------> SUCCESS | CANCELED | EXECUTION_FAILED
                                                           + selected_candidate_id
```

A failed motion is not retried with another candidate: the arm may have stopped anywhere, where the other plans no longer start.

## Planning with MTC

[`MtcMotionBackend`][mtc] builds one MTC task per target and plans in `move_group`'s planning scene.

```text
plan_to_candidates(candidates, profile, budget)
 |
 |-- planning scene <-- move_group get_planning_scene, once per goal
 |      MoveIt cannot apply all of it (object in an unknown frame) --> no plan
 |-- poses into the model frame through TF at their stamps, one shared wait of 0.5 s
 |
 '-- for each candidate in order, share = time left / candidates left
        |
        |  PTP:  start state --> motion <-- IK (up to 8 solutions, <= min(0.5 s, share/2))
        |                        |
        |                        +- joint interpolation (0.01 rad collision step)
        |                        '- OMPL where interpolation collides
        |
        |  LIN:  start state --> CartesianPath, the whole straight line or nothing
        |
        '-- solutions sorted by cost (joint-space path length):
            keep the cheapest whose trajectory passes find_trajectory_error()
```

- A named target is planned the same way as `PTP`, without IK: interpolation, then OMPL.
- `PTP` plans to several IK solutions because the first one can be an elbow or wrist flip several radians longer than needed.
- `find_trajectory_error()` skips a plan with no points, non-finite positions, or time that runs back or stands still while joints move.
- Time a candidate does not use goes to the candidates after it.

## Execution

[`TaskSolutionExecutor`][executor] sends the chosen solution to `move_group`'s `execute_task_solution` action and waits until the arm is at rest.

```text
send goal --(cancel before send)--> CANCELED, nothing moved
   |
   v
wait for result ---- cancel request ----> cancel goal, wait until move_group ends it --> CANCELED
   |            ---- planned time + 30 s -> cancel goal, wait --------------------------> EXECUTION_FAILED
   |            ---- no answer / no stop -> throw ------------------------------------> INTERNAL_ERROR
   v
SUCCESS, or EXECUTION_FAILED if move_group aborted
```

Unlike MTC's `Task::execute()`, it waits for `move_group` after a cancel request, so a result means the arm stopped.

## Known limits

- KDL does not converge reliably at a wrist singularity (joint 5 at 0), as in the LWA 4P poses `home`, `work1` and `work2`.
  Whether a `LIN` can start there depends on its direction: from `work1`, 1 cm along the tool Z plans, 1 cm along the tool X does not.
  `PTP` may fail to a pose whose only collision-free solutions are singular.
- The selection cost formula is a placeholder until consolidation D02.
- The budget and a cancel request do not interrupt a planner call that already runs.
  IK ends within 0.5 s and OMPL within the candidate's share, but joint interpolation and `CartesianPath` always run to their end.

[interfaces]: ../../src/manipulation_interfaces/README.md
[architecture]: architecture.md
[core]: ../../src/manipulation_skill_server/include/manipulation_skill_server/go_to_position.hpp
[mtc]: ../../src/manipulation_skill_server/include/manipulation_skill_server/mtc_motion_backend.hpp
[executor]: ../../src/manipulation_skill_server/include/manipulation_skill_server/task_solution_executor.hpp
