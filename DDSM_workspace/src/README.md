# DDSM mobile manipulator with SO-101

Workspace: `DDSM_workspace` (packages in `src`). ROS 2 Lyrical, Gazebo Sim 10.x, `ros_gz`, `gz_ros2_control`, Nav2, slam_toolbox.

## Chassis dimensions and assumptions

The supplied STL is interpreted as millimetres. It is rotated +90° about Z
to put wheel axes along ROS Y and its long dimension along ROS X.

| Quantity | Simulation model |
|---|---:|
| Chassis envelope | 331.12 × 270.00 × 81.25 mm |
| Axle centers in `base_link` | x = ±147.449 mm, z = −41.220 mm |
| Wheel centers in Y | ±153.000 mm |
| Wheel size and mass per wheel | Ø100 × 30 mm, 0.35 kg assumed |
| Minimum chassis clearance at nominal ride height | 34.97 mm |
| Chassis mass and center of mass | 3.823 kg, (0.695, −0.298, 12.935) mm |
| LiDAR height above floor | 0.330 m |
| SO-101 mount height above floor | 0.420 m |

The chassis inertia is calculated by integrating the signed tetrahedral
volumes of the STL at a uniform assumed density of 2700 kg/m³. The tensor
is expressed at the center of mass in ROS axes, with diagonal entries
(0.0271122, 0.0352365, 0.0611696) kg·m² and off-diagonals
Ixy = 0.00012744, Ixz = −0.00005530, Iyz = −0.00002686 kg·m².
Wheels use solid-cylinder inertia. The arm pedestal, LiDAR post and camera
mast use their model dimensions and assumed masses. Measure the actual
assembled chassis and wheels before applying these values to hardware.

## Run the DDSM mission

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py \
  odometry_source:=ground_truth object_source:=ground_truth
```

The pose-backed odometry mode is specific to Gazebo. LiDAR still provides
the scans for SLAM and docking. To test wheel odometry, use
`odometry_source:=wheel`. The cameras are enabled by default. For a
headless run, add `gui:=false rviz:=false`.

Frontier goals are ranked using frontier length and the amount of unknown map
space within a local lookahead radius, with travel distance and turn size as
costs. Reached goals use a smaller revisit radius than failed goals, so a
successful viewpoint does not suppress nearby frontiers in other directions.
Tune the information estimate when exploring with:

```bash
ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py \
  explore:=true information_radius:=2.5 information_weight:=0.5 visited_radius:=0.25
```

`information_radius` is in metres. Increasing `information_weight` favors
frontiers with more unknown cells nearby; lowering `visited_radius` allows
more closely spaced viewpoints after a goal succeeds.

## Language commands with a local vision model

Language commands use a local vision-language model to check the command and
the current chassis-camera image. The model can start the configured red-cube
transfer, describe the image, or reject an unsupported request. Nav2, the
mission state machine, and the arm grasp planner produce and execute motion;
the model never sends wheel or joint commands. The pickup/drop-off stations
remain configured in `mobile_manipulator_bringup/config/mission.yaml`.

Install `llama.cpp` once with its official Linux installer, then start the free Qwen3-VL 2B quantized model in
its own terminal. This model is about 1.1 GB on disk; its vision encoder and
runtime need additional memory. The initial GPU offload is limited because
Gazebo shares the laptop's 4 GB GPU. The model weights use the Apache 2.0
license. A current `llama.cpp` build is required for Qwen3-VL.

```bash
curl -LsSf https://llama.app/install.sh | sh
llama serve -hf Qwen/Qwen3-VL-2B-Instruct-GGUF:Q4_K_M \
  -a qwen3-vl --host 127.0.0.1 --port 8080 --ctx-size 4096 -ngl 10
```

In another terminal, launch with camera-based cube detection and language
commands enabled. Language mode starts frontier exploration automatically and
holds the mission until mapping completes and you send a command:

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py \
  language_commands:=true object_source:=perception odometry_source:=ground_truth
```

After the camera feed appears, send a text command from another ROS-sourced
terminal and read the decision status:

```bash
ros2 topic pub --once /mission/language_command std_msgs/msg/String \
  "{data: 'Please take the red block to the green square.'}"
ros2 topic echo /mission/language_status --qos-durability transient_local
```

The command text and resized chassis-camera frame stay on the computer and
are sent to the local model server. No API key or paid service is needed.
Use `language_commands:=false` to run without the language interface.
This interface accepts text over a ROS topic; microphone speech recognition
is not included.

## Browser control panel

Rebuild once to install the page, and install the ROS WebSocket bridge:

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --symlink-install \
  --packages-select mobile_manipulator_bringup
source install/setup.bash
sudo apt install ros-lyrical-rosbridge-server
```

Start the bridge in a separate terminal:

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

In one more terminal, serve the bundled page and open `http://127.0.0.1:8000`:

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
source install/setup.bash
python3 -m http.server 8000 \
  --directory "$(ros2 pkg prefix mobile_manipulator_bringup)/share/mobile_manipulator_bringup/ui" \
  --bind 127.0.0.1
```

The page connects to rosbridge on port 9090 and provides quick task buttons,
a custom command box, mission status, and a cancel button. Keep the browser on
the same laptop as ROS; the page uses a local WebSocket connection.

## Gazebo validation

The autonomous mission completed with both cameras enabled in headless mode.
The cube rose 59 mm on pickup and finished 26.4 mm from the marker center.
During the run, the sampled map-to-odometry correction peaked at 13.3 mm
and 0.20°. Translation stayed below one 50 mm map cell. These values apply
to the Gazebo pose-backed odometry run. The encoder-only run matched
straight distance (0.751 m estimated vs 0.752 m actual), but estimated
177.8° for a 91.1° turn and missed the arc endpoint by 0.788 m.
Use the pose-backed mode for this Gazebo demonstration.

## Packages

| Package | Contents |
|---|---|
| `so101_description` | SO-101 URDF (vendor export), reusable xacro macros (`so101_arm.xacro`, `so101.ros2_control.xacro`, `so101.gazebo.xacro`), anchored standalone model, controller YAML, standalone Gazebo launch, pick-and-place test world |
| `so101_manipulation` | URDF-driven FK / Jacobian / IK, quintic trajectories, capsule-vs-box collision checks, grasp planner, ROS arm interface, controller smoke test, pick-and-place demo, workspace report, controller diagnosis script, 54 unit tests |
| `four_wheel_robot_description` | base-only robot and the combined `mobile_manipulator.urdf.xacro` (one model, one TF tree), LiDAR and RGB-D camera macros |
| `four_wheel_robot_gazebo` | worlds, base bring-up (Gazebo + SLAM + Nav2), bridge, spawn, `odom_tf_broadcaster` |
| `frontier_explorer` | frontier exploration ranked by nearby unknown-space gain, with costmap-aware goals, separate failed/reached goal suppression, watchdog, termination, and map save |
| `mobile_manipulator_bringup` | one-command launch, mission coordinator (state machine), RGB-D object detector, docking, odometry calibration, TF audit, stability report, system smoke test, evaluation |

## Build

```bash
cd /path/to/DDSM_workspace
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
```

Offline unit tests (no simulator needed):

```bash
cd /path/to/DDSM_workspace/src/so101_manipulation && python3 -m pytest test -q          # kinematics, IK, planning
cd /path/to/DDSM_workspace/src/frontier_explorer && python3 -m pytest test/test_frontier_core.py -q
cd /path/to/DDSM_workspace/src/mobile_manipulator_bringup && python3 -m pytest test -q   # docking, perception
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
| H | `ros2 run mobile_manipulator_bringup system_smoke_test --ros-args -p use_sim_time:=true`; `bash src/mobile_manipulator_bringup/scripts/run_trials.sh 5 known`; `ros2 run mobile_manipulator_bringup evaluate` | `results.md` + plots in the evaluation output directory |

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
                         ├─ lidar_bracket, lidar_link   (x = +0.180, z = +0.23878 m, FOV ±1.65 rad)
                         ├─ arm_mount ─ arm_base_link ─ shoulder_link ─ upper_arm_link ─ lower_arm_link
                         │                ─ wrist_link ─ gripper_link ─┬─ gripper_frame_link (tool)
                         │                                             └─ moving_jaw_so101_v1_link
                         └─ camera_mast_link, camera_link ─ camera_optical_link
```

`arm_base_link` is at base_link (0.040, 0, 0.32878), i.e. 0.42 m above the floor. The counters are 0.40 m tall. Tool frame convention, checked with FK: +Z is the approach direction and +X is the jaw closing direction.

## Design decisions

* **LiDAR on the front bumper.** On top of the chassis the scan plane would pass through the arm base, and every arm motion would leave phantom obstacles in the map. The cost is a ~190° field of view.
* **Docking.** Nav2 brings the robot to a staging pose about 0.5 m from the counter. A slow LiDAR-servoed approach then closes the gap to 0.10 m and squares the robot to the counter face. The mission reverses out again before calling Nav2. Without this step the footprint and inflation would keep the arm out of reach.
* **Virtual grasp (`DetachableJoint`).** Gazebo friction grasping is unreliable, so the cube is attached once the jaws close. The attach is refused unless the tool is within 3 cm of the object, and with ground truth the grasp is confirmed by checking that the object actually rose. Set `use_attach:=false` to test pure-physics grasping.
* **5-DOF IK.** The solver works on position plus approach direction (5 constraints). Wrist roll is then chosen so the jaws line up with the cube faces. A vertical approach is infeasible over much of the workspace because of the wrist_flex limit, so the planner tries tilts of 0–60°.
* **Separate arm and gripper controllers.** The gripper's goal tolerance is disabled because the jaw stalls on the object. Grasp success is verified separately.

## Known limitations / things to verify in your simulator

* **Gripper.** The simulated 40 mm cube uses a 0.77 rad open command and a 0.0 rad close command.
* **gz_ros2_control position gain.** `position_proportional_gain` is set as a `<hardware>` param. Older `gz_ros2_control` releases read it elsewhere, and the default of 0.1 makes motion very slow.
* **DetachableJoint at startup.** Some gz-sim versions create the joint on startup. The arm interface publishes a detach as soon as it starts.
* **Wheel separation.** `wheel_separation_effective` starts at 0.46 m. A turn-in-place calibration does not predict skid-steer slip on arcs. Use `odometry_source:=ground_truth` on the mobile simulation launch to map from the Gazebo base pose, or use `odom_calibration` in wheel mode to measure slip.
* **Mission poses.** The mission's map-frame poses assume a fresh SLAM map started at the spawn pose (0, 0, 0). The ground-truth object source assumes map ≈ world for the same reason.
* **Collision model.** Collision checks use capsules and boxes, not meshes, and the planner does not do Cartesian straight-line descents. Use MoveIt 2 if you need either.
