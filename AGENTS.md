# AGENTS.md

Rules for agents and developers in this repository.
Read them before you change anything.

## Do not bloat

This applies to every document, README, code comment and pull request text.

- **Write only what the reader needs and cannot see** in the code, an interface file or another document.
- **Write only what is true:** facts checked in the code or in a run, and decisions somebody made.
  No invented problems, no lists of options, no plans for "later".
- **Change an existing document instead of adding one.**
  Create a new file only when a person asks for it.
- **Replace or delete what is outdated.**
  No dated updates below old text, no finished plans, no superseded proposals: the history is in git.

## 1. What this repository is

- The manipulation subsystem of the RoboCup-FEI robot for RoboCup 2027 (healthcare): a Schunk LWA 4P arm, a WSG 50 gripper, an FTM 75 force/torque sensor and a RealSense D435 on the wrist.
- A fork of [`Tomas-Jurov/lwa4p_driver`](https://github.com/Tomas-Jurov/lwa4p_driver), who owns the driver, the robot model, the MoveIt configuration and the Gazebo simulation.
  The team owns everything on top.
- ROS 2 Jazzy only.
  The repository root is the colcon workspace.

## 2. Branches and merging

**Every file that exists in `main` is byte-identical in `devel`.**
These are the files of `Tomas-Jurov`: `src/lwa4p_driver`, `src/lwa4p_description`, `src/lwa4p_moveit_config`, `src/lwa4p_gazebo`, `README.md`, `LICENSE`, `.gitignore`, `80-can.rules` and most of `docker/`.
Never change or reformat them in `devel`; CI rejects it.

- `main` mirrors the upstream `main` and changes only through "Sync fork", followed right away by a pull request `main → devel`.
- Work branches start from `devel` and return to it by pull request.
- To change an upstream file, branch from `main` and open a pull request into `Tomas-Jurov/lwa4p_driver:main`.
  To only make it behave differently, wrap it: an own xacro, launch arguments, parameter overrides.
- Merge commits only, never squash or rebase-merge.
  Force-push only to your own work branch.
- People open and merge pull requests; agents prepare branches and push only when asked.
  Check that the base repository is `RoboCup-FEI/manipulation-lwa4p`: GitHub proposes the upstream one.
- The repository is public: commit only with a GitHub `noreply` address.

CI on pull requests into `devel` checks:

| Check | Run it locally |
| --- | --- |
| Upstream files are untouched | `.github/scripts/check_main_files_untouched.sh` |
| The workspace builds and our tests pass, including the contract with the upstream robot model | `colcon build`, `colcon test` |
| Our C/C++ is formatted and passes cpplint | `.github/scripts/format_cpp.sh`, after `git add`: it skips untracked files |

Other linters run only where a package's tests enable them, and nothing checks `isaac_sim/`.

## 3. Where our code goes

- ROS packages in `src/<name>/`, Isaac Sim in `isaac_sim/`, documents in `docs/` (in `docs/<package>/` if they concern one package).
  A package itself holds only a `README.md`.
- The `lwa4p_` prefix is only for code tied to this hardware.
  Everything above the action interface uses no robot names; robot specifics come from parameters.
- The upstream `.gitignore` ignores any directory named `isaac`, `*.csv`, `*.log`, `*.ply` and `charuco*`.
  Put our own rules into a nested `.gitignore`.
- Do not commit anything generated from the robot model (URDF, USD, SRDF): generate it at build or run time.
- Our code is MIT (`LICENSE-TEAM`), without per-file headers; turn the copyright linters off as `src/manipulation_skill_server/CMakeLists.txt` does.
  Never change upstream licenses.
- Credit external sources in the README of the package that uses them.

## 4. Code style

- **C++:** C++17, ROS 2 style, 100 columns; `.github/scripts/format_cpp.sh` is the reference (needs clang-format 18 and a sourced Jazzy).
  No `.clang-format` in the root or in `src/`.
  Headers are `.hpp` with `#pragma once` under `include/<package>/`.
  Types in `PascalCase`, functions and variables in `snake_case`, members end with `_`, constants in `UPPER_CASE`.
- **Python:** PEP 8, 99 columns, single quotes, the `ament` linters.
- **Split nodes:** `<name>_node.cpp` (only `main` and spin), `<name>_ros.cpp` (ROS interface, no logic), and logic that builds and tests without `rclcpp`.
  Logic uses message types directly; do not mirror them in own types.
- **Packages:** parameters in YAML, launch files in Python, resources through the ament index.
- **Markdown:** one sentence per line, a language on every code block, GitHub handles instead of names.

## 5. Build and run

```bash
docker build -f docker/Dockerfile.jazzy_correct -t lwa4p:jazzy .   # team image, packages only
docker/run_jazzy_hybrid.sh                                         # ROS side in the image, Isaac Sim on the host
colcon build --symlink-install                                     # on a native Jazzy machine
```

- Use `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` everywhere.
- Declare dependencies in `package.xml`, not in the Dockerfile; check first that a Jazzy binary exists.
- `docker/Dockerfile.jazzy_correct` is our copy of the upstream `docker/Dockerfile.jazzy`: carry upstream changes over by hand.
- Start Isaac Sim as in [isaac_sim/README.md](isaac_sim/README.md), the skill server as in [lwa4p_bringup](src/lwa4p_bringup/README.md).

## 6. Backends

Isaac Sim is the main backend; the real arm waits until after the demo at the end of January 2027.
Mock hardware is for tests without physics.
We do not use Gazebo.

- Everything above the action level works unchanged on every backend: `arm_controller/follow_joint_trajectory`, `gripper_controller/gripper_cmd`, `/joint_states`, TF.
  In Isaac Sim the gripper is still a trajectory controller; the [roadmap](docs/manipulation_skill_server/v2_roadmap.md#one-gripper-interface) adds an adapter.
- Isaac Sim uses the real robot's model and ROS names, real physics without the upstream Gazebo workarounds, and no private `ros2_control` API.
- Reuse the physics, import and camera code of [`DaverSVK/ARM_simulation`](https://github.com/DaverSVK/ARM_simulation), made for this team, and credit it.

## 7. Limits of the real arm

They hold until the new upstream driver is in `main`; plan within them in simulation too, which accepts what the robot rejects.

- **Speed:** 0.5 rad/s and 0.4 rad/s² in MoveIt with scaling 0.8, 30°/s in the driver.
  Faster moves trip undervoltage (`0x3222`).
- **The driver rejects a trajectory** with a segment above 1.05 × its speed limit, a point within 3° of a drive limit, or a start more than 2° from the current position.
  It aborts on a tracking error above 8°.
- **No streaming input:** no MoveIt Servo and no velocity control.
- **CAN:** the arm is on `can0`; the gripper and the FTM 75 share `can1` in separate processes, each filtering its own IDs.
- **FTM 75:** only raw counts until a confirmed `calibration_matrix` is in `ftm.yaml`.

## 8. The robot model

- Read kinematics, geometry and calibration from TF or the URDF; do not copy the numbers.
- MoveIt plans in `world`, the arm base; the mobile base stands still while the arm moves.
- `gripper_tcp` is the IK tip and the frame of grasp poses, 15 mm above the fingertips.
- Reach with the gripper pointing down is about 0.5 m at table height.
- Open with upstream: the tool length (10 mm off the 2018 diploma model), moving `gripper_tcp` to the finger pads, and the camera calibration, about 30 mm off the newer one the AI team uses.

## 9. Safety

- **Never** run anything that talks to `can0` or `can1` (`bringup.launch.py`, `real.launch.py`, `backend:=real`, the driver, gripper and FTM nodes, `~/enable`, `test_move`, `gripper_cmd`) unless the user says the robot is ready and someone is at the E-stop.
- Do not raise velocity or acceleration limits unless asked.
- Do not install system packages or use `sudo` without asking.

## 10. Design rules

Tasks: [TODO](docs/TODO.md).
Decisions and who makes them: [consolidation](docs/manipulation_interface_consolidation.md).
Next and dropped: [roadmap](docs/manipulation_skill_server/v2_roadmap.md).
The server today: [architecture](docs/manipulation_skill_server/architecture.md).

- Do not implement an open question without a recorded decision, and do not propose dropped items again.
- Ask `dmitriiognev` or `yomvol` before changing the layers of the server, its runner or its worker.
- Skills talk to MoveIt, MTC, `/joint_states`, TF and the gripper backend, never to `controller_manager` or simulator services.
- MTC plans only inside `GoToPosition`; it needs `ExecuteTaskSolutionCapability` in `move_group`, which our launch files enable.
- Straight moves use MTC `CartesianPath`, not Pilz LIN, and KDL stays the IK solver: the alternatives were no better in a prototype.
- Named poses live in our YAML, not in the behaviour tree or the upstream SRDF.
- No parallel driver for the real arm in `devel`; ask for new driver features upstream.
- Do not port the logic of the removed upstream examples `bin_pick.py` and `pick_tube.py`: the team writes its own.
- From Patrik Bakyta's diploma, use models and measurements with credit, not algorithms.
