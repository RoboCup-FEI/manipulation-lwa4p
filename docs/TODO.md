# TODO

Where development goes now, in order.
Remove what is done and replace what is outdated; the history is in git.

## Goal

**Qualification video by the end of January 2027.**
Simulation and integration only, with the AI team first and navigation later.
The next milestone is a pick-and-place demo in Isaac Sim, with the whole chain from a detected object to the pick.
It runs in two containers: perception with the behaviour tree, and manipulation.

## Manipulation, in order

1. [ ] **Interfaces only,** as a small commit of its own: the `Grip` fields `object_pose` and `object_size`, the code `OBJECT_LOST`, the message of the holding topic.
   `Dima-Kunyov` waits for exactly this; the adapter and the logic behind the interfaces follow in parallel.
   `dmitriiognev`
2. [ ] **Holding state** for the behaviour tree, with `OBJECT_LOST` ([roadmap](manipulation_skill_server/v2_roadmap.md#holding-state)).
   `dmitriiognev`
3. [ ] **Attach the held object in MoveIt** as a collision box ([roadmap](manipulation_skill_server/v2_roadmap.md#held-object-in-the-planning-scene)).
   `dmitriiognev`
4. [ ] **One gripper interface:** an adapter that serves `GripperCommand` in Isaac Sim ([roadmap](manipulation_skill_server/v2_roadmap.md#one-gripper-interface)).
   `yomvol`
5. [ ] **Docker compose** for the demo: our container and the one of the AI team.
   `docker/Dockerfile.jazzy_correct` and `docker/run_jazzy_hybrid.sh` exist, with Isaac Sim on the host.
   `yomvol`
6. [ ] **The whole chain** in Isaac Sim, then the video.
   The demo needs an observation pose, a place pose and a grip force.

Alongside: run `DetectGrasps` on the four instruments of `medical` and record `object_proxy_size` (`meoranka`).

## AI team

- [ ] `Pivoriy`: the container with perception and the behaviour tree; the bottom of the object box on the support plane.
- [ ] `Dima-Kunyov`: the behaviour tree for the demo with a fixed arm, on our new interfaces (1).
- [ ] `devlogix958`: the ROS part of the middleman and its clients of our three actions.

## Backlog

- Grip force from the motor current in Isaac Sim.
- Inverse kinematics: the singularity at joint 5, and other solvers.
- Manipulation of small objects.
- `Grip` checks the width of the object it holds.
- Remove `backend:=gazebo` from `lwa4p_bringup`.
- Base and arm in one simulation: the navigation model has no arm and ours has no base.
  The final URDF of the base is not available yet.
- Hospital Controller doors in the Isaac Sim arena: `meoranka`.

### Real arm

The demo in Isaac Sim does not need it.
`devel` has only the Python driver.
The C++ driver is in the branch `cpp-canopen-driver` of `Tomas-Jurov`, and `lwa4p_bringup` does not start it.

Both drivers:

- [ ] **`Grip` and `Release` on the real WSG 50.**
  Both drivers come with the same `gripper_node`, and the `GripperCommand` backend ([#15](https://github.com/RoboCup-FEI/manipulation-lwa4p/pull/15)) is not tested on it.
  Check with and without an object, and record the outcome and the finger gap.
- [ ] **Drive limits:** compare them with ±170°, and ±155° of `arm_3_joint`; the C++ driver logs them at start.
  The URDF already stays 4° inside these, more than the Python driver (3°) and the C++ driver (2°) ask for.
- [ ] **First trial,** someone at the E-stop.
  Before it: #15 passes on mock hardware and in Isaac Sim.
  Set both `robot_description_planning` scaling factors low, such as 0.1, in [`skill_server.yaml`](../src/lwa4p_bringup/config/skill_server.yaml); otherwise the server plans with 0.8.
  Order: joint zeros without any grip, with targets high above the table; `Grip` and `Release` on the table; a short pick-and-place.
  Record how long the arm takes to stop after a cancel.
- [ ] **Readiness,** can wait: enable the drives before the first goal, because until then a motion ends with `EXECUTION_FAILED`.
  A goal can also come before `move_group` knows the joints ([startup window](manipulation_skill_server/architecture.md#known-limit-startup-window)).
  A code of its own needs the AI team first: their client blocks on an unknown code.

Python driver:

- [ ] With the measured joint zeros of `Tomas-Jurov` it rejects goals within 0.42° of the lower URDF limit of `arm_3_joint`, if the drive limits match.

C++ driver:

- [ ] **Run it on Jazzy** with the clock fix ([Tomas-Jurov/lwa4p_driver#5](https://github.com/Tomas-Jurov/lwa4p_driver/pull/5)), so far tried only in simulation.
  Its README names Humble; `can_interface:=sim` runs it without the arm.
- It clips speed and position instead of rejecting a trajectory.
  `arm_controller` then aborts the goal if the arm is 0.12 rad off the plan on the way, or 0.01 rad at the end after 2 s.
  Slow the planning, not the driver's `max_velocity`.
