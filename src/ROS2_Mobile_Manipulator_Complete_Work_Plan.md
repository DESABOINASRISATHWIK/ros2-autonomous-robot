# ROS 2 Autonomous Mobile Manipulator — Complete Work Plan

**Project:** Four-wheel differential-drive robot + SO-101 arm, Gazebo Sim, ROS 2 Lyrical  
**Workspace:** `~/ROBOT` (source: `~/ROBOT/src`)  
**Goal:** Autonomously explore/map, navigate to a pickup location, grasp and transport an object, and place it at a destination.

> **Status convention:** `[x]` implemented and verified; `[~]` implemented in code and verified offline (unit tests / static checks) but **not yet run in Gazebo** — run the listed command to close it; `[ ]` pending.
>
> **Update 2026-11-20:** code for Phases A–H was written against the repository (`src.zip`). ROS 2 / Gazebo were not available in the authoring environment, so every simulator-side item is `[~]` until you run it. Offline: 54 kinematics/planning tests, 4 frontier tests, 10 docking/perception tests pass; all URDF/xacro files expand to a single connected tree. See `src/README.md` for commands.

### Bugs found while inspecting the repository (fixed)

| # | Problem | Fix |
|---|---|---|
| 1 | Nav2 used `robot_radius: 0.30`; the chassis half-diagonal is ~0.52 m (wheels to y = ±0.38) | full-robot `footprint` polygons (base: ±0.42 × ±0.40; with arm/LiDAR: x to +0.57) |
| 2 | `so101.urdf` pointed at `/home/sathwik/ROBOT/install/.../so101_controllers.yaml` | xacro `$(find so101_description)` / launch-resolved path |
| 3 | Current `so101.urdf` has **no world anchor** (`world→base_link` was removed) → the standalone arm is a free body | `so101_standalone.urdf.xacro` welds `arm_base_link` to `world` at the table height |
| 4 | Combined xacro put the arm plate (z 0.10–0.12) and LiDAR (z 0.125) both at the chassis centre → overlapping bodies and the scan plane through the arm | arm at the front of the chassis, LiDAR on a front-bumper bracket below the arm |
| 5 | Base-only `robot_sim.launch.py` spawned arm controllers on timers | base launch is arm-free; combined launch chains spawners on process exit |
| 6 | `diff_drive wheel_separation` 1.28 m vs geometric 0.68 m, undocumented | kept as `wheel_separation_effective` (skid-steer), `odom_calibration` tool measures the right value |
| 7 | `/cmd_vel` bridged bidirectionally (`@`) | ROS→gz only (`]`) |
| 8 | CMake installed non-existent `rviz/`, `meshes/` folders; stray `build/ install/ log/` inside `four_wheel_robot_gazebo/launch/` | conditional install; stray build folders removed |


## 1. Workspace and existing components

```text
~/ROBOT/
├── src/
│   ├── four_wheel_robot_description/  # Mobile base URDF/Xacro, meshes
│   ├── four_wheel_robot_gazebo/       # Gazebo integration, launches/config
│   ├── frontier_explorer/            # Frontier selection and Nav2 goals
│   ├── so101_description/
│   │   ├── urdf/so101.urdf
│   │   ├── meshes/
│   │   ├── launch/display.launch.py
│   │   ├── config/so101_controllers.yaml
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── SO-ARM100/                    # Upstream SO-101 source assets
├── install/
└── maps/
```

### Physical and interface assumptions (verify against actual URDF before integration)

| Item | Known configuration |
|---|---|
| Mobile base body | Approximately 0.80 m long × 0.56–0.68 m wide × 0.20 m high; width values in prior notes differ |
| Wheel radius / width | 0.15 m / 0.08 m |
| Wheel center offsets | x = ±0.30 m, y = ±0.34 m, z ≈ −0.10 m |
| Diff-drive wheel separation | Currently intended 0.68 m; verify physical left/right contact-center spacing |
| LiDAR | 360°, 720 samples, ~0.12–10 m, `/scan`, `lidar_link` |
| Arm | SO-101: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper` |
| Temporary standalone arm anchor | `world` → `base_link` fixed joint; **remove/replace** for mobile mounting |
| ROS/Gazebo | ROS 2 Lyrical, Gazebo Sim 10.x, `ros_gz_bridge`, `gz_ros2_control` |

**Important:** Exact SO-101 link lengths, masses, inertias, joint axes, limits, mesh offsets, and tool transform must be read from `so101.urdf`; they are not verified here. Do not invent them.

## 2. Completed or substantially implemented

- [x] Build four-wheel mobile base description and spawn in Gazebo.
- [x] Set up differential-drive motion, `/cmd_vel`, `/odom`, wheel joints, and ROS–Gazebo bridges.
- [x] Add 2D LiDAR and bridge `/scan`.
- [x] Run SLAM Toolbox and display map in RViz.
- [x] Configure Nav2 planner/controller/costmaps; navigate to manually assigned goals.
- [x] Implement frontier goal selection and submit at least one accepted Nav2 goal.
- [x] Import SO-101 URDF/meshes; validate with `check_urdf`.
- [x] Visualize and manipulate arm joints with RViz joint-state GUI.
- [x] Spawn visible standalone SO-101 in Gazebo after setting `GZ_SIM_RESOURCE_PATH`.
- [x] Load `gz_ros2_control`; verify `/controller_manager` and six available position command interfaces.
- [~] Validate SLAM, TF, odometry, and exploration robustness over long autonomous runs. → tools: `tf_audit`, `odom_calibration`, hardened `frontier_explorer`.
- [~] Complete SO-101 controller activation: controller loads/configures but activation timed out. → see Phase A.

## 3. Phase A — Unblock standalone SO-101 control (critical path)

### A1. Diagnose the current controller activation timeout

**Observed:** `joint_state_broadcaster` loads and configures; activation fails with `Switch controller timed out after 5 seconds!`. Gazebo also reported `Desired controller update period (0.01 s) is slower than the gazebo simulation period (0 s)`.

- [~] Verify Gazebo is **unpaused**, simulation clock advances, and physics iterations occur; inspect world control/physics settings and logs. *(launch now always passes `-r`; `diagnose_controllers.sh` check 1 reads `/world/<w>/stats` and prints the un-pause command. The warning “simulation period (0 s)” most likely means the first update ran with dt = 0, i.e. paused.)*
- [~] Verify `/clock` is bridged, progressing, and all relevant ROS nodes use simulation time consistently.
- [~] Inspect `gz_ros2_control` update callbacks, Gazebo server log, controller-manager state, and `ros2 control list_controllers`.
- [~] Check for duplicate robot spawns and controller managers; spawn SO-101 only once per world.
- [~] Verify controller-manager update rate and physics timestep are sensible; **do not assume the warning alone proves the cause**.
- [~] Activate `joint_state_broadcaster`; verify `/joint_states` publishes changing, timestamped joint data.
- [~] Activate `arm_controller`; confirm all six position interfaces become **claimed**. *(now `arm_controller` (5 joints) + `gripper_controller` (1) — six claimed in total; spawners use `--switch-timeout 30` and run only after the spawn process exits)*

Useful checks (with ROS and workspace sourced):

```bash
ros2 run so101_manipulation diagnose_controllers.sh   # runs all checks below + interpretation
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /clock --once
ros2 topic hz /clock
ros2 topic echo /joint_states --once
ros2 node list | grep -E 'controller|gz_ros'
gz topic -l | grep clock
```

### A2. Command and verify the arm

- [~] Send safe, small trajectory commands through the controller action interface.
- [~] Verify each of five arm joints moves in Gazebo in the intended direction.
- [~] Verify gripper open/close positions and physical limits.
- [~] Compare commanded versus measured joint positions, velocities, and settling time.
- [~] Test joint-limit enforcement, trajectory duration, emergency stop/cancel, and restart behavior.
- [~] Ensure GUI `joint_state_publisher_gui` is **not simultaneously fabricating joint states** when using simulated joint feedback.

**Exit criterion:** All six joints respond reproducibly to trajectory commands and publish valid state feedback.

→ `ros2 launch so101_manipulation arm_smoke_test.launch.py` (per-joint ±0.25 rad steps: final error, overshoot, settling time, direction; gripper; out-of-limit rejection; cancel mid-motion). `display.launch.py` no longer runs alongside Gazebo.

## 4. Phase B — Make standalone arm simulation reproducible

- [~] Create a dedicated SO-101 Gazebo launch that starts the world, sets resource paths, publishes robot description, spawns exactly once, and starts controllers in order.
- [~] Replace hard-coded `/home/sathwik/.../install/.../so101_controllers.yaml` with a package-resolved launch parameter or other portable configuration mechanism.
- [~] Set `GZ_SIM_RESOURCE_PATH` in the launch environment; include package mesh directories.
- [~] Verify visual/collision meshes, mass/inertia, collision response, gravity, stable anchoring, and joint damping.
- [~] Add a fixed worktable and graspable test cube with known size, mass, friction, and pose.
- [~] Save a deterministic test world and initial arm pose.
- [~] Document build and launch commands in the repository README.

**Exit criterion:** A clean workspace build plus one launch command starts a stable controllable arm and test object.

→ `so101_description/launch/gazebo.launch.py`, `worlds/so101_pick_place.sdf` (table top 0.40 m, 4 cm/50 g cube with ground-truth pose publisher, place marker), joint damping added in the macro, `README.md`.

## 5. Phase C — Kinematics, planning, and manipulation

### C1. Coordinate frames and kinematics

- [x] Identify arm base, all joint frames, wrist/tool frame, and gripper contact frame from URDF. *(root `arm_base_link`, tool `gripper_frame_link`: +Z approach, +X jaw closing — checked with FK)*
- [x] Implement forward kinematics (FK) from URDF joint origins/axes; verify against TF/robot state.
- [x] Implement geometric or numerical inverse kinematics (IK) for reachable target poses; include joint limits, multiple seeds, and convergence failure reporting.
- [x] Implement or validate Jacobian, singularity handling, and manipulability checks.
- [x] Define reachable workspace and approach directions; account for gripper geometry and table collisions. *(`workspace_report`: at the table plane top-down reach ≤ 0.32 m, with tilt ≤ 0.44 m; vertical approach is limited by the wrist_flex limit, so the planner tries tilts 0–60°)*
- [x] Add unit tests for FK/IK consistency, boundary configurations, and unreachable targets.

### C2. Trajectory and collision-safe motion

- [x] Implement joint-space trajectories with velocity/acceleration limits and smooth timing.
- [x] Add collision checking against arm links, base, table, and target environment. *(capsule-vs-box; conservative, not mesh-level)*
- [x] Plan home → pre-grasp → grasp → lift → carry → pre-place → place → retreat → home.
- [~] Handle failed IK, blocked paths, timeout, and aborted controller goals safely.

### C3. Grasping and standalone demonstration

- [~] Define gripper opening, grasp pose, closure force/position strategy, and release behavior.
- [~] Test object contact, slip, gravity, collision filtering, and whether Gazebo grasping needs a dedicated attachment/grasp mechanism.
- [~] Execute pick-and-place with **known object pose** before introducing perception.
- [~] Repeat at several reachable poses and object sizes; record success/failure reasons.

**Exit criterion:** The standalone SO-101 reliably picks up, moves, and releases an object in Gazebo without manual joint sliders.

→ `ros2 launch so101_manipulation pick_place_demo.launch.py trials:=6`. Grasp = jaws close + `DetachableJoint` attach (refused unless tool within 3 cm of the object) with ground-truth lift verification; `use_attach:=false` tests pure friction grasping.

## 6. Phase D — Harden the mobile base autonomy

- [~] Recheck base dimensions, wheel separation, wheel radius, wheel contact, and differential-drive kinematics.
- [~] Validate `/odom` against ground truth for straight lines, turns, and combined paths.
- [~] Diagnose map shifts after collisions/rotations; check scan timestamps, wheel slip, extrinsics, and SLAM configuration.
- [~] Diagnose `TF_OLD_DATA`; ensure **exactly one authoritative publisher** for each dynamic transform, especially `odom → base_link`.
- [~] Verify consistent `/clock` and `use_sim_time` across SLAM, TF broadcaster, Nav2, explorer, and bridges.
- [~] Calibrate Nav2 robot footprint/inflation for the **full robot geometry**, not just the bare chassis.
- [~] Test navigation recovery, obstacle avoidance, goal cancellation, and behavior near walls.
- [~] Improve frontier filtering, reachability, repeated-goal suppression, exploration termination, and handling of unreachable frontiers.
- [~] Save/reload maps and compare localization consistency across runs.

**Exit criterion:** The base can map/explore and reliably reach target poses without persistent TF errors or collisions.

→ `odom_calibration` (straight / spin / arc vs gz ground truth, suggests effective wheel separation — a wrong separation rotates odometry and is a prime suspect for map shifts after rotations), `tf_audit` (backwards/repeated stamps, multiple parents, wall-vs-sim time), footprint polygons, `frontier_explorer` rewrite (clusters, costmap-safe goals, scoring, blacklist, no-progress watchdog, `/exploration_complete`, map save via slam_toolbox).

## 7. Phase E — Mount SO-101 on the mobile robot

- [~] Choose arm mounting position/orientation on the chassis, based on reach, stability, and LiDAR field of view.
- [~] Verify chassis payload and tipping stability with arm extended and carrying an object.
- [~] Merge mobile base and SO-101 into **one coherent URDF/Xacro model** with unique link/joint names and one connected TF tree.
- [~] Remove standalone SO-101 `world → base_link` joint and resolve duplicate `base_link` naming; use a dedicated arm base link and a fixed mounting joint to the chassis.
- [~] Update collision geometry, inertias, and visual meshes for the combined robot.
- [~] Integrate base and arm controllers without conflicting controller managers/hardware interfaces.
- [~] Preserve `/cmd_vel`, `/odom`, `/scan`, joint feedback, and correct transforms.
- [~] Ensure arm motion does not intersect chassis, wheels, LiDAR, or environment.
- [~] Verify robot stability during arm extension, object pickup, and base motion.

**Exit criterion:** One Gazebo robot contains the working mobile base and controllable SO-101 with correct TF and collision geometry.

→ `four_wheel_robot_description/urdf/mobile_manipulator.urdf.xacro`: 20 links / 19 joints, single root `base_link`, no duplicate names (checked offline). Arm at base_link (0.32, 0, 0.12); LiDAR front bumper; mast RGB-D camera. Base = gz DiffDrive, arm = the only controller manager. `stability_report`: CoM x ≈ 0.03 m, worst static margin 0.27 m over 300 random arm poses + 50 g.

## 8. Phase F — Coordinate navigation with manipulation

- [~] Define pickup/place station poses and safe base approach offsets using arm workspace reach.
- [~] Convert target object poses from `map`/camera frame into the arm base frame using TF.
- [~] Implement a mission coordinator/state machine or behavior tree:

```text
INITIALIZE
  → EXPLORE / LOAD MAP
  → SELECT OBJECT + PICKUP GOAL
  → NAVIGATE TO PICKUP
  → VERIFY BASE STOPPED
  → LOCALIZE OBJECT
  → ARM PRE-GRASP
  → GRASP + VERIFY
  → LIFT + STOW ARM
  → NAVIGATE TO DROP-OFF
  → VERIFY BASE STOPPED
  → PLACE + RELEASE
  → STOW ARM
  → SUCCESS / NEXT TASK
```

- [~] Prevent driving during unsafe arm poses; stow arm before base navigation.
- [~] Implement action feedback, retries, cancellation, recovery, and safe fallback states.
- [~] Test map-frame navigation goal ↔ base pose ↔ arm-frame target transformations.
- [~] Validate full mission first using **known object and destination poses**.

**Exit criterion:** Autonomous navigation + arm control completes a known-pose transport task end to end.

→ `ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py` (`mission_coordinator`: the state machine above + LiDAR docking/undocking, stow enforcement, base-stopped check, retries, `/mission/cancel`, FAILSAFE, JSON report). Pickup/drop-off counters are in `worlds/mobile_manipulation.world`.

## 9. Phase G — Perception and fully autonomous operation

- [~] Add and calibrate an RGB or RGB-D camera (wrist-mounted or base-mounted); choose field of view and mounting transform.
- [~] Bridge camera topics into ROS 2 and verify timestamps, camera info, and TF.
- [~] Implement object detection/segmentation and 3D localization or an appropriate planar-pose estimator.
- [~] Estimate graspable pose, object dimensions, confidence, and collision constraints.
- [~] Implement target selection, pickup eligibility, and re-observation if pose uncertainty is high.
- [~] Add placement target recognition or configured drop-off pose.
- [~] Handle unknown objects, false detections, occlusion, missed grasps, and navigation failures.
- [ ] Test in multiple cluttered Gazebo worlds with varied starting positions. *(launch takes `world`, `x`, `y`, `yaw`; extra worlds still to be made)*

**Exit criterion:** The robot can locate, navigate to, grasp, transport, and place objects with no manually entered object coordinates during the run.

→ `object_source:=perception`: mast RGB-D camera, `object_detector` (HSV blob → depth back-projection → TF to map → top-face centre + min-area-rectangle yaw + confidence; ≤ 1 cm / 5° on synthetic renders), arm swings aside to an observe pose, ≥ 3 consistent detections required, re-observation on grasp failure. Station poses are still configured (drop-off = configured station, not recognised).

## 10. Phase H — Testing, evaluation, and deliverables

### Tests

- [~] **Control:** joint tracking error, overshoot, settling time, limits, controller restart.
- [x] **Kinematics:** FK/IK position/orientation errors, reachability, singularities.
- [~] **Grasp:** success rate, slip, placement error, different object poses/masses.
- [~] **Navigation:** goal success, collision count, localization drift, path length, completion time.
- [~] **Exploration:** map coverage, redundant travel, unreachable-frontier handling.
- [~] **Integrated missions:** success rate, recovery behavior, elapsed time, repeated trials.
- [ ] **Stress cases:** obstacles, changed starting pose, noisy sensing, unreachable targets, gripper failure.

### Repository deliverables

- [~] One-command combined simulation launch and separate standalone test launches.
- [~] Version-controlled URDF/Xacro, meshes references, worlds, YAML configurations, launch files, and Python packages.
- [~] Reproducible setup/build instructions with dependency versions and environment variables.
- [~] Automated or scripted smoke tests for controllers, TF, sensor topics, and Nav2 action servers.
- [ ] Saved maps, test scenarios, logs, metrics, plots, and demo video.
- [~] Architecture diagram, frame diagram, system limitations, and final technical report. *(README has architecture, frames, limitations; final report pending results)*

## 11. Recommended execution order and milestones

| Milestone | Priority | Proof of completion |
|---|---|---|
| M1 — Fix controller activation | Immediate | `joint_state_broadcaster` and `arm_controller` both active |
| M2 — Move arm | Immediate | All six joints follow commands with measured feedback |
| M3 — Standalone manipulation | High | Known-pose cube picked and placed reliably |
| M4 — Stable base autonomy | High | TF/SLAM/Nav2/frontier tests pass |
| M5 — Combined robot | High | One URDF, one TF tree, working base and arm |
| M6 — Known-pose end-to-end mission | High | Navigate, grasp, transport, place |
| M7 — Perception-driven mission | Medium | Object localization and autonomous grasp selection |
| M8 — Evaluation and documentation | High | Reproducible trials, results, report and demo |

## 12. Immediate next session — exact starting point (updated)

```bash
cd ~/ROBOT && colcon build --symlink-install && source install/setup.bash
ros2 launch so101_description gazebo.launch.py                 # terminal 1
ros2 run so101_manipulation diagnose_controllers.sh             # terminal 2 -> fix the first FAIL
ros2 launch so101_manipulation arm_smoke_test.launch.py         # M1 + M2
ros2 launch so101_manipulation pick_place_demo.launch.py        # M3
ros2 run mobile_manipulator_bringup odom_calibration ...        # M4 (base sim)
ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py   # M5 + M6
```

Original checklist:

1. Start **one** Gazebo world and **one** SO-101 instance; verify physics is unpaused.
2. Check ROS and Gazebo simulation clocks and the controller-manager logs.
3. Diagnose the `Switch controller timed out after 5 seconds` failure; do not randomly alter controller YAML or URDF.
4. Activate the joint-state broadcaster and confirm `/joint_states`.
5. Activate the arm trajectory controller and verify position interfaces are claimed.
6. Command a small safe movement and verify measured joint feedback.
7. Only then move to FK/IK and pick-and-place.

**Critical dependency:** Do not start combined mobile manipulation until standalone SO-101 control and grasping work reliably.
