# Architecture

How the skill server is built, which thread does what, and how a goal ends.
The actions themselves: [GoToPosition][go], [Grip and Release][gripper].

## Layers

```text
            go_to_position        grip         release           ROS actions
                  |                 |             |
+-----------------v-----------------v-------------v-----------+
| SkillServer (skill_server_ros.cpp)                          |  _ros
|   parameters, three action servers, no logic                |
|   every goal ---> BusyTaskRunner (one worker, no queue)     |
+-----------------------------+-------------------------------+
                              | goal + CancelCheck
+-----------------------------v-------------------------------+
| go_to_position()          grip()          release()         |  _core
|        |                      \             /               |  no rclcpp,
|  MotionBackend                GripperBackend                |  no MoveIt
+--------+---------------------------------+------------------+
         |                                 |
+--------v------------------+   +----------v-----------------+
| MtcMotionBackend          |   | TrajectoryGripperBackend   |  _mtc, _gripper
|  + TaskSolutionExecutor   |   |                            |
+---+-------------------+---+   +-----+----------------+-----+
    |                   |             |                |
  move_group:         TF       gripper_controller/   joint_states
  get_planning_scene           follow_joint_trajectory
  execute_task_solution
```

| Library | Holds | Depends on |
| --- | --- | --- |
| `manipulation_skill_server_core` | the three action functions, [`BusyTaskRunner`][runner], the backend interfaces [`MotionBackend`][motion], [`GripperBackend`][gripper_backend] | `manipulation_interfaces` messages only |
| `manipulation_skill_server_ros` | [`SkillServer`][ros]: parameters, action servers | core, `rclcpp_action` |
| `manipulation_skill_server_mtc` | [`MtcMotionBackend`][mtc], [`TaskSolutionExecutor`][executor] | core, MoveIt, MTC, TF |
| `manipulation_skill_server_gripper` | [`TrajectoryGripperBackend`][trajectory_gripper] | core, `control_msgs` |

The core is tested with fake backends; a new robot or simulator needs only a new backend.
The details of each class are in its header.

## Threads

```text
main thread            spinner thread                  worker thread
                       (SingleThreadedExecutor)        (BusyTaskRunner)
-----------            ------------------------        ----------------
block SIGINT, SIGTERM
create node, backends,
SkillServer
sigwait() ...          goal arrives
                       accept, submit ---------------> go_to_position() / grip() / release()
                       move_group, TF, joint_states    blocks; polls futures and the
                       callbacks <------------------>  cancel request every 10 ms
                       result <----------------------- deliver
```

- The worker blocks while the executor spins in another thread, so the adapters wait on futures and never spin the node themselves.
- Every wait polls with `POLL_PERIOD` (10 ms) on the steady clock ([`polling.hpp`][polling]): ROS time stands still while a simulator is paused.
- The cancel request of a goal is a `CancelCheck`: the goal is canceling, or the server is stopping.

## Goal lifecycle

```text
goal --> accepted (always) --> BusyTaskRunner::submit
                                 |
         runner faulted? --yes--> INTERNAL_ERROR
                                 |
         worker busy?    --yes--> BUSY             never runs
                                 |
                                 v
                           worker runs the action
                                 |
         throws?         --yes--> INTERNAL_ERROR   runner faulted until restart
                                 |
                                 v
                           worker free, then deliver the result
```

| Outcome code | Goal status |
| --- | --- |
| `SUCCESS` | `SUCCEEDED` |
| `CANCELED` | `CANCELED` |
| any other | `ABORTED` |

- The worker is free before the result goes out, so a caller may send its next goal at once without `BUSY`.
- One runner serves all three actions: a `Grip` during a motion ends with `BUSY`.

## Errors

- A backend returns an `Outcome` for every failure it can explain; the arm or fingers are then at rest.
- A backend throws only when it cannot tell whether the joints still move, for example `move_group` does not answer or does not stop after a cancel request.
  The runner turns that into `INTERNAL_ERROR` and refuses every later goal: restart the server.
- A missing or invalid parameter stops the node at start with exit code 1.

## Shutdown

```text
SIGINT / SIGTERM --> sigwait() returns --> ~SkillServer: stopping = true
                                              |
                     running goal sees the cancel request, stops the arm
                                              |
                     runner joins the worker --> action servers destroyed
                                              |
                     executor cancelled --> rclcpp::shutdown()
```

The node handles the signals itself, not `rclcpp`: the arm must be stopped while ROS still works.

## Known limit: startup window

The server accepts goals before `move_group` has joint states of the arm; such a goal ends with `EXECUTION_FAILED`.
Wait until `move_group` has them before the first goal.

[go]: go_to_position.md
[gripper]: grip_release.md
[runner]: ../../src/manipulation_skill_server/include/manipulation_skill_server/busy_task_runner.hpp
[motion]: ../../src/manipulation_skill_server/include/manipulation_skill_server/motion_backend.hpp
[gripper_backend]: ../../src/manipulation_skill_server/include/manipulation_skill_server/gripper_backend.hpp
[ros]: ../../src/manipulation_skill_server/include/manipulation_skill_server/skill_server_ros.hpp
[mtc]: ../../src/manipulation_skill_server/include/manipulation_skill_server/mtc_motion_backend.hpp
[executor]: ../../src/manipulation_skill_server/include/manipulation_skill_server/task_solution_executor.hpp
[trajectory_gripper]: ../../src/manipulation_skill_server/include/manipulation_skill_server/trajectory_gripper_backend.hpp
[polling]: ../../src/manipulation_skill_server/include/manipulation_skill_server/polling.hpp
