# TODO

Where development goes now, in order.
Remove what is done and replace what is outdated; the history is in git.

## Goal

**Qualification video by the end of January 2027.**
Simulation and integration only, with the AI team first and navigation later.
The next milestone is a pick-and-place demo in Isaac Sim, with the whole chain from a detected object to the pick.
It runs in two containers: perception with the behaviour tree, and manipulation.

## Manipulation, in order

1. [ ] **Pull request** from `server/grip-release-kiss` into `devel`.
   `dmitriiognev`
2. [ ] **MoveIt in the `medical` world**, in #13: the table as an obstacle, and `world:=medical` in the README.
   `isaac_moveit.launch.py` accepts only `lab` and `table`, and reads obstacles only from an SDF file in `lwa4p_gazebo`.
   It needs a small SDF file with the table in `manipulation_isaac_sim`, a launch file that finds it there, and an entry in `worlds.yaml`.
   `dmitriiognev`
3. [ ] **Interfaces only,** as a small commit of its own: the `Grip` fields `object_pose` and `object_size`, the code `OBJECT_LOST`, the message of the holding topic.
   `Dima-Kunyov` waits for exactly this; the adapter and the logic behind the interfaces follow in parallel.
   `dmitriiognev`
4. [ ] **Holding state** for the behaviour tree, with `OBJECT_LOST` ([roadmap](manipulation_skill_server/v2_roadmap.md#holding-state)).
   `dmitriiognev`
5. [ ] **Attach the held object in MoveIt** as a collision box ([roadmap](manipulation_skill_server/v2_roadmap.md#held-object-in-the-planning-scene)).
   `dmitriiognev`
6. [ ] **One gripper interface:** an adapter that serves `GripperCommand` in Isaac Sim ([roadmap](manipulation_skill_server/v2_roadmap.md#one-gripper-interface)).
   `yomvol`
7. [ ] **Docker compose** for the demo: our container and the one of the AI team.
   `docker/Dockerfile.jazzy_correct` and `docker/run_jazzy_hybrid.sh` exist, with Isaac Sim on the host.
   `yomvol`
8. [ ] **The whole chain** in Isaac Sim, then the video.
   The demo needs an observation pose, a place pose and a grip force.

Alongside: run `DetectGrasps` on the four instruments of `medical` and record `object_proxy_size` (`meoranka`).

## AI team

- [ ] `Pivoriy`: the container with perception and the behaviour tree; the bottom of the object box on the support plane.
- [ ] `Dima-Kunyov`: the behaviour tree for the demo with a fixed arm, on our new interfaces (3).
- [ ] `devlogix958`: the ROS part of the middleman and its clients of our three actions.

## Backlog

- `docs/manipulation_implementation_proposal.md` and `docs/manipulation_architecture.txt`: delete or update, as agreed with `yomvol`.
- Grip force from the motor current in Isaac Sim.
- Inverse kinematics: the singularity at joint 5, and other solvers.
- Manipulation of small objects.
- `Grip` checks the width of the object it holds.
- The real arm: see the roadmap.
- Remove `backend:=gazebo` from `lwa4p_bringup`.
- Base and arm in one simulation: the navigation model has no arm and ours has no base.
  The final URDF of the base is not available yet.
- Hospital Controller doors in the Isaac Sim arena: `meoranka`.
