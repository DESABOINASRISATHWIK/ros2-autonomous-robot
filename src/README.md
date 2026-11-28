# ROS 2 Autonomous Mobile Manipulator — four-wheel base + SO-101

Workspace: `~/ROBOT` (packages in `~/ROBOT/src`). ROS 2 Lyrical, Gazebo Sim 10.x, `ros_gz`, `gz_ros2_control`, Nav2, slam_toolbox.

## Packages

| Package | Contents |
|---|---|
| `so101_description` | SO-101 URDF (vendor export), reusable xacro macros (`so101_arm.xacro`, `so101.ros2_control.xacro`, `so101.gazebo.xacro`), anchored standalone model, controller YAML, standalone Gazebo launch, pick-and-place test world |
| `so101_manipulation` | URDF-driven FK / Jacobian / IK, quintic trajectories, capsule-vs-box collision checks, grasp planner, ROS arm interface, controller smoke test, pick-and-place demo, workspace report, controller diagnosis script, 54 unit tests |
| `four_wheel_robot_description` | base-only robot and the combined `mobile_manipulator.urdf.xacro` (one model, one TF tree), LiDAR and RGB-D camera macros |
| `four_wheel_robot_gazebo` | worlds, base bring-up (Gazebo + SLAM + Nav2), bridge, spawn, `odom_tf_broadcaster` |
| `frontier_explorer` | hardened frontier exploration (clustering, costmap-aware goals, blacklist, watchdog, termination, map save) |
| `mobile_manipulator_bringup` | one-command launch, mission coordinator (state machine), RGB-D object detector, docking, odometry calibration, TF audit, stability report, system smoke test, evaluation |

## Build

```bash
cd ~/ROBOT
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
```

Offline unit tests (no simulator needed):

```bash
cd ~/ROBOT/src/so101_manipulation && python3 -m pytest test -q          # kinematics, IK, planning
cd ~/ROBOT/src/frontier_explorer && python3 -m pytest test/test_frontier_core.py -q
cd ~/ROBOT/src/mobile_manipulator_bringup && python3 -m pytest test -q   # docking, perception
```

## Run — in the order of the work plan

| Phase | Command | What “done” looks like |
|---|---|---|
| A1 | `ros2 launch so101_description gazebo.launch.py` then, in a second terminal, `ros2 run so101_manipulation diagnose_controllers.sh` | all checks pass; `ros2 control list_controllers` shows 3 active controllers, 6 position interfaces claimed |
| A2 | `ros2 launch so101_manipulation arm_smoke_test.launch.py` | `SMOKE TEST PASSED`, CSV + JSON in `~/.ros/so101_tests/<time>/` |
| C1 | `ros2 run so101_manipulation workspace_report` | reach maps in `~/.ros/so101_workspace/` |
| C3 | `ros2 launch so101_manipulation pick_place_demo.launch.py trials:=6` | cube moved A→B→A…, success rate + placement error in `~/.ros/so101_tests/pick_place_*.json` |
| D | `ros2 launch four_wheel_robot_gazebo robot_sim.launch.py explore:=true` | map built, `/exploration_complete` = true |
| D | `ros2 run mobile_manipulator_bringup odom_calibration --ros-args -p use_sim_time:=true` (base sim running, Nav2 idle) | yaw error < 2 % after setting the suggested `wheel_separation_effective` |
| D | `ros2 run mobile_manipulator_bringup tf_audit --ros-args -p use_sim_time:=true` | `NO PROBLEMS FOUND` |
| E | `ros2 launch four_wheel_robot_description display.launch.py model:=mobile_manipulator`; `ros2 run mobile_manipulator_bringup stability_report` | single tree in RViz; `STABLE` |
| E–F | `ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py` | `/mission/state` goes to `SUCCESS`; report in `~/.ros/mission_logs/` |
| G | `ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py object_source:=perception` | same, with the cube pose from the camera |
| H | `ros2 run mobile_manipulator_bringup system_smoke_test --ros-args -p use_sim_time:=true`; `bash src/mobile_manipulator_bringup/scripts/run_trials.sh 5 known`; `ros2 run mobile_manipulator_bringup evaluate` | `results.md` + plots in `~/ROBOT/results/` |

Mission control: `ros2 service call /mission/cancel std_srvs/srv/Trigger` (stops base and arm, keeps any held object), `ros2 service call /mission/start std_srvs/srv/Trigger` (run again; use `-p autostart:=false` to wait for it).

## Architecture

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Sim (mobile_manipulation.world)"]
    DD[DiffDrive system] ; LID[gpu_lidar] ; CAM[rgbd_camera]
    GRC[gz_ros2_control<br/>controller_manager] ; DJ[DetachableJoint] ; PP[PosePublisher<br/>ground truth]
  end
  BR[ros_gz_bridge]
  Gazebo <--> BR
  BR -- /odom --> OTF[odom_tf_broadcaster] -- odom→base_footprint --> TF((TF))
  BR -- /scan --> SLAM[slam_toolbox] -- /map, map→odom --> TF
  SLAM --> NAV[Nav2]
  NAV -- /cmd_vel --> BR
  BR -- /scan --> FE[frontier_explorer] -- NavigateToPose --> NAV
  BR -- /camera/* --> DET[object_detector] -- /detected_object --> MC
  GRC -- /joint_states --> RSP[robot_state_publisher] --> TF
  MC[mission_coordinator] -- NavigateToPose --> NAV
  MC -- /cmd_vel (docking) --> BR
  MC -- FollowJointTrajectory --> GRC
  MC -- /so101/attach, detach --> BR
  BR -- /ground_truth/* --> MC
```

Only one node publishes each dynamic transform: `odom→base_footprint` = `odom_tf_broadcaster` (the gz `/model/<name>/tf` topic is deliberately not bridged), `map→odom` = slam_toolbox, wheel and arm joints = robot_state_publisher.

## Frames (mobile manipulator)

```
map ─ odom ─ base_footprint ─ base_link ─┬─ {front,rear}_{left,right}_wheel
                         ├─ lidar_bracket, lidar_link   (x = +0.45, z = +0.03, FOV ±1.65 rad)
                         ├─ arm_mount ─ arm_base_link ─ shoulder_link ─ upper_arm_link ─ lower_arm_link
                         │                ─ wrist_link ─ gripper_link ─┬─ gripper_frame_link (tool)
                         │                                             └─ moving_jaw_so101_v1_link
                         └─ camera_mast_link, camera_link ─ camera_optical_link
```

`arm_base_link` is at base_link (0.32, 0, 0.12), i.e. 0.42 m above the floor. The counters are 0.40 m tall. Tool frame convention, checked with FK: +Z is the approach direction and +X is the jaw closing direction.

## Design decisions

* **LiDAR on the front bumper.** On top of the chassis the scan plane would pass through the arm base, and every arm motion would leave phantom obstacles in the map. The cost is a ~190° field of view.
* **Docking.** Nav2 brings the robot to a staging pose about 0.5 m from the counter. A slow LiDAR-servoed approach then closes the gap to 0.10 m and squares the robot to the counter face. The mission reverses out again before calling Nav2. Without this step the footprint and inflation would keep the arm out of reach.
* **Virtual grasp (`DetachableJoint`).** Gazebo friction grasping is unreliable, so the cube is attached once the jaws close. The attach is refused unless the tool is within 3 cm of the object, and with ground truth the grasp is confirmed by checking that the object actually rose. Set `use_attach:=false` to test pure-physics grasping.
* **5-DOF IK.** The solver works on position plus approach direction (5 constraints). Wrist roll is then chosen so the jaws line up with the cube faces. A vertical approach is infeasible over much of the workspace because of the wrist_flex limit, so the planner tries tilts of 0–60°.
* **Separate arm and gripper controllers.** The gripper's goal tolerance is disabled because the jaw stalls on the object. Grasp success is verified separately.

## Known limitations / things to verify in your simulator

* **None of this has been run in Gazebo yet.** I wrote and tested it without ROS, Gazebo or xacro available. The xacros were expanded with a minimal stand-in, and the kinematics, planning, docking and perception code were unit-tested. Expect some small fixes on the first launch.
* **Gripper direction.** `gripper_open: 1.0` and `gripper_closed: 0.0` are assumptions about which jaw direction is open. The smoke test prints the measured values; swap them if needed.
* **gz_ros2_control position gain.** `position_proportional_gain` is set as a `<hardware>` param. Older `gz_ros2_control` releases read it elsewhere, and the default of 0.1 makes motion very slow.
* **DetachableJoint at startup.** Some gz-sim versions create the joint on startup. The arm interface publishes a detach as soon as it starts.
* **Wheel separation.** `wheel_separation_effective` defaults to 1.28 m. A turn-in-place calibration does not predict skid-steer slip on arcs. Use `odometry_source:=ground_truth` on the mobile simulation launch to map from the Gazebo base pose, or use `odom_calibration` in wheel mode to measure slip.
* **Mission poses.** The mission's map-frame poses assume a fresh SLAM map started at the spawn pose (0, 0, 0). The ground-truth object source assumes map ≈ world for the same reason.
* **Collision model.** Collision checks use capsules and boxes, not meshes, and the planner does not do Cartesian straight-line descents. Use MoveIt 2 if you need either.
