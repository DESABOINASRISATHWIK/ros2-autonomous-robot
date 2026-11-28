"""Mission coordinator: navigate -> dock -> grasp -> transport -> place (Phase F/G).

    ros2 run mobile_manipulator_bringup mission_coordinator --ros-args --params-file mission.yaml

State machine (published on /mission/state):

  INITIALIZE -> [EXPLORE] -> SELECT_OBJECT -> NAVIGATE_TO_PICKUP -> DOCK
  -> VERIFY_STOPPED -> LOCALIZE_OBJECT -> GRASP (pre-grasp, grasp, verify,
  lift, stow) -> UNDOCK -> NAVIGATE_TO_DROPOFF -> DOCK -> VERIFY_STOPPED
  -> PLACE (pre-place, place, release, retreat, stow) -> UNDOCK -> SUCCESS
  any failure -> FAILSAFE (stop base, stow arm, keep object) -> FAILED

Safety rules enforced here (not left to the operator):
  * the arm is stowed (|q - stow| < 0.15 rad) before ANY base motion;
  * the base must be stationary (odom) before any arm motion near the counter;
  * docking/undocking are slow straight-line moves using the front LiDAR;
  * /mission/cancel (std_srvs/Trigger) cancels Nav2 + arm goals and stops the base.
Every run writes a JSON report (state durations, retries, outcome, placement
error if ground truth is available) to ~/.ros/mission_logs/.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
import rclpy.time
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from so101_manipulation.arm_interface import ArmInterface, spin_in_background, wait_future
from so101_manipulation.collision import Box, box_at
from so101_manipulation.executor import execute_plan
from so101_manipulation.grasp_planner import GraspConfig, GraspPlanner

from .docking import front_face
from .geom import pose_to_matrix, transform_to_matrix, wrap, xyzyaw_to_matrix, yaw_of, yaw_to_quat


class MissionFailed(Exception):
    pass


class MissionCoordinator(Node):
    def __init__(self):
        super().__init__('mission_coordinator')
        d = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.pickup_station = list(d('pickup_station', [2.23, 1.0, 0.0]))
        self.dropoff_station = list(d('dropoff_station', [-0.43, 3.0, math.pi]))
        self.object_source = d('object_source', 'known')
        self.known_object = list(d('known_object', [3.08, 1.0, 0.42, 0.2]))
        self.obj_size = np.array(d('object_size', [0.04, 0.04, 0.04]), float)
        self.object_model = d('object_model', 'pickup_cube')
        self.perception_topic = d('perception_topic', '/detected_object')
        self.perception_timeout = float(d('perception_timeout', 10.0))
        self.perception_min_conf = float(d('perception_min_confidence', 0.5))
        self.place_depth = float(d('place_depth_from_edge', 0.08))
        self.place_lateral = float(d('place_lateral_offset', 0.0))
        self.drop_marker_xy = list(d('drop_marker_world_xy', [-1.28, 3.0]))
        self.drop_height = float(d('dropoff_surface_height', 0.40))
        self.dock_range = float(d('dock_range', 0.10))
        self.dock_speed = float(d('dock_speed', 0.06))
        self.dock_max_travel = float(d('dock_max_travel', 1.0))
        self.dock_sector = math.radians(float(d('dock_sector_deg', 10.0)))
        self.undock_distance = float(d('undock_distance', 0.45))
        self.explore_first = bool(d('explore_first', False))
        self.explore_timeout = float(d('explore_timeout', 900.0))
        self.nav_retries = int(d('nav_retries', 2))
        self.grasp_retries = int(d('grasp_retries', 2))
        self.repeat = int(d('repeat', 1))
        self.stow = np.array(d('stow_pose', [0.0, -1.70, 1.60, 0.80, 0.0]), float)
        # arm swung aside so it does not occlude the mast camera's view of the counter
        self.observe = np.array(d('observe_pose', [1.2, -1.70, 1.60, 0.80, 0.0]), float)
        self.autostart = bool(d('autostart', True))
        self.map_frame = d('map_frame', 'map')
        self.base_frame = d('base_frame', 'base_link')
        self.arm_frame = d('arm_base_frame', 'arm_base_link')
        self.lidar_frame = d('lidar_frame', 'lidar_link')
        self.cfg = GraspConfig(home=list(self.stow),
                               gripper_open=float(d('gripper_open', GraspConfig.gripper_open)),
                               gripper_closed=float(d('gripper_closed', 0.0)),
                               use_attach=bool(d('use_attach', True)))

        self.cb = ReentrantCallbackGroup()
        self.arm = ArmInterface(self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=False)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(String, '/mission/state', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan = None
        self.odom = None
        self.explored = False
        self.detections = []
        self.gt_obj = None
        self.gt_robot = None
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data,
                                 callback_group=self.cb)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20, callback_group=self.cb)
        self.create_subscription(Bool, '/exploration_complete', self._on_explored, latched,
                                 callback_group=self.cb)
        self.create_subscription(PoseStamped, self.perception_topic, self._on_detection, 10,
                                 callback_group=self.cb)
        self.create_subscription(Float32, self.perception_topic + '/confidence', self._on_conf, 10,
                                 callback_group=self.cb)
        self.create_subscription(PoseStamped, '/ground_truth/object_pose', self._on_gt, 10,
                                 callback_group=self.cb)
        self.create_subscription(PoseStamped, '/ground_truth/robot_pose', self._on_gt_robot, 10,
                                 callback_group=self.cb)
        self.create_service(Trigger, '/mission/cancel', self._on_cancel, callback_group=self.cb)
        self.create_service(Trigger, '/mission/start', self._on_start, callback_group=self.cb)
        self.cancel_requested = False
        self.nav_goal = None
        self.running = False
        self.holding = False
        self.docked = False
        self.report = {}
        self.state = 'IDLE'
        self._last_conf = 1.0
        # height of the pickup counter top (used when a later cycle brings the object back)
        self.pickup_height = float(self.known_object[2] - self.obj_size[2] / 2)

    # ================================================================ inputs
    def _on_scan(self, m):
        self.scan = m

    def _on_odom(self, m):
        self.odom = m

    def _on_explored(self, m):
        self.explored = bool(m.data)

    def _on_conf(self, m):
        self._last_conf = float(m.data)

    def _on_detection(self, m: PoseStamped):
        self.detections.append((time.monotonic(), m, self._last_conf))
        self.detections = self.detections[-30:]

    def _on_gt(self, m: PoseStamped):
        self.gt_obj = (time.monotonic(), pose_to_matrix(m.pose))

    def _on_gt_robot(self, m: PoseStamped):
        self.gt_robot = (time.monotonic(), pose_to_matrix(m.pose))

    def _on_cancel(self, _req, res):
        self.get_logger().warning('CANCEL requested')
        self.cancel_requested = True
        if self.nav_goal is not None:
            self.nav_goal.cancel_goal_async()
        self.arm.cancel_all()
        self.stop_base()
        res.success, res.message = True, 'cancel requested'
        return res

    def _on_start(self, _req, res):
        if self.running:
            res.success, res.message = False, 'mission already running'
        else:
            self.cancel_requested = False
            threading.Thread(target=self.run, daemon=True).start()
            res.success, res.message = True, 'started'
        return res

    # ================================================================ helpers
    def set_state(self, s, info=''):
        self.state = s
        self.state_pub.publish(String(data=s))
        self.get_logger().info(f'==> {s} {info}')

    def check_cancel(self):
        if self.cancel_requested:
            raise MissionFailed('cancelled by operator')

    def lookup(self, target, source, timeout=2.0):
        t0 = time.monotonic()
        while True:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
                return transform_to_matrix(tf.transform)
            except Exception as e:  # noqa: BLE001
                if time.monotonic() - t0 > timeout:
                    raise MissionFailed(f'TF {target} <- {source} unavailable: {e}')
                time.sleep(0.05)

    def stop_base(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)

    def base_speed(self):
        if self.odom is None:
            return math.inf, math.inf
        t = self.odom.twist.twist
        return math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)

    def odom_pose(self):
        p = self.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(pose_to_matrix(p))

    def front_face(self, half_angle=None):
        """(range to the surface straight ahead, heading error to its normal)."""
        s = self.scan
        if s is None:
            return None, 0.0
        return front_face(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                          half_angle or self.dock_sector)

    # ================================================================ arm safety
    def ensure_stowed(self):
        q = self.arm.joint_positions()
        if q is None:
            raise MissionFailed('no arm joint state')
        if np.max(np.abs(q - self.stow)) < 0.15:
            return
        self.get_logger().info('stowing arm before base motion')
        ok, msg = self.arm.move_joints([self.stow], speed=0.5, check_collisions=False)
        if not ok:
            raise MissionFailed(f'cannot stow arm: {msg}')

    def wait_stopped(self, timeout=5.0):
        t0, still = time.monotonic(), None
        self.stop_base()
        while time.monotonic() - t0 < timeout:
            v, w = self.base_speed()
            if v < 0.01 and w < 0.02:
                still = still or time.monotonic()
                if time.monotonic() - still > 0.5:
                    return
            else:
                still = None
            time.sleep(0.05)
        raise MissionFailed('base did not come to rest')

    # ================================================================ base motion
    def navigate(self, station, label):
        self.ensure_stowed()
        x, y, yaw = station
        last = ''
        for attempt in range(self.nav_retries + 1):
            self.check_cancel()
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.map_frame
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            _, _, qz, qw = yaw_to_quat(yaw)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw
            fut = self.nav.send_goal_async(goal)
            if not wait_future(fut, 10.0) or not fut.result().accepted:
                last = 'goal rejected'
                continue
            self.nav_goal = fut.result()
            rf = self.nav_goal.get_result_async()
            done = wait_future(rf, 600.0)
            self.nav_goal = None
            if done and rf.result().status == GoalStatus.STATUS_SUCCEEDED:
                self.report['nav_attempts'][label] = attempt + 1
                return
            last = f'status {rf.result().status if done else "timeout"}'
            self.get_logger().warning(f'navigation to {label} failed ({last}), attempt {attempt + 1}')
            self.check_cancel()
            self.drive_straight(-0.25, 0.08)        # small back-off before retrying
        raise MissionFailed(f'navigation to {label} failed: {last}')

    def drive_straight(self, distance, speed, stop_range=None):
        """Odometry-closed straight move; distance<0 reverses.
        stop_range: stop early when the front face is closer than this."""
        if self.odom is None:
            raise MissionFailed('no /odom')
        x0, y0, yaw0 = self.odom_pose()
        t0 = time.monotonic()
        tmax = abs(distance) / max(speed, 1e-3) * 3 + 5
        try:
            while not self.cancel_requested:
                x, y, yaw = self.odom_pose()
                travelled = math.hypot(x - x0, y - y0)
                if travelled >= abs(distance):
                    break
                if stop_range is not None:
                    r, _ = self.front_face()
                    if r is not None and r <= stop_range:
                        break
                if time.monotonic() - t0 > tmax:
                    raise MissionFailed('straight move timed out')
                cmd = Twist()
                cmd.linear.x = math.copysign(speed, distance)
                cmd.angular.z = -1.5 * wrap(yaw - yaw0)
                self.cmd_pub.publish(cmd)
                time.sleep(0.05)
        finally:
            self.stop_base()

    def dock(self):
        """Creep forward until the counter face is dock_range ahead, squaring up to it."""
        self.ensure_stowed()
        r, _ = self.front_face()
        if r is None:
            raise MissionFailed('no surface detected ahead for docking')
        x0, y0, _ = self.odom_pose()
        t0 = time.monotonic()
        t_in_range = None
        try:
            while True:
                self.check_cancel()
                r, ang = self.front_face()
                if r is None:
                    raise MissionFailed('lost the counter face while docking')
                err = r - self.dock_range
                x, y, _ = self.odom_pose()
                if math.hypot(x - x0, y - y0) > self.dock_max_travel:
                    raise MissionFailed(f'docking travelled > {self.dock_max_travel} m')
                if time.monotonic() - t0 > 60:
                    raise MissionFailed('docking timed out')
                if err <= 0.003:
                    t_in_range = t_in_range or time.monotonic()
                    # squared up, or give the heading correction at most 3 s
                    if abs(ang) < math.radians(2) or time.monotonic() - t_in_range > 3.0:
                        break
                cmd = Twist()
                cmd.linear.x = float(np.clip(0.8 * err, 0.0, self.dock_speed)) if err > 0.003 else 0.0
                cmd.angular.z = float(np.clip(-1.2 * ang, -0.2, 0.2))
                self.cmd_pub.publish(cmd)
                time.sleep(0.05)
        finally:
            self.stop_base()
        self.docked = True
        r, ang = self.front_face()
        self.get_logger().info(f'docked: face at {r:.3f} m, misalignment {math.degrees(ang):.1f} deg')
        return r

    def undock(self):
        if not self.docked:
            return
        self.ensure_stowed()
        self.drive_straight(-self.undock_distance, 0.1)
        self.docked = False

    # ================================================================ perception
    def world_from_map(self):
        reading = self.gt_robot
        if reading is None or time.monotonic() - reading[0] > 2.0:
            raise MissionFailed('no ground-truth robot pose (/ground_truth/robot_pose)')
        # Gazebo publishes the pose of the ground-level model root.
        return reading[1] @ np.linalg.inv(self.lookup(self.map_frame, 'base_footprint'))

    def object_in_map(self):
        """Return 4x4 object pose in the map frame according to object_source."""
        src = self.object_source
        if src == 'ground_truth':
            if self.gt_obj is None or time.monotonic() - self.gt_obj[0] > 2.0:
                raise MissionFailed('no ground-truth object pose (/ground_truth/object_pose)')
            return np.linalg.inv(self.world_from_map()) @ self.gt_obj[1], 'ground_truth'
        if src == 'perception':
            t0 = time.monotonic()
            self.detections.clear()
            while time.monotonic() - t0 < self.perception_timeout:
                self.check_cancel()
                good = [d for d in self.detections
                        if d[2] >= self.perception_min_conf and d[1].header.frame_id == self.map_frame]
                if len(good) >= 3:
                    P = np.array([[d[1].pose.position.x, d[1].pose.position.y, d[1].pose.position.z]
                                  for d in good[-5:]])
                    if np.max(np.linalg.norm(P - P.mean(0), axis=1)) < 0.02:
                        T = pose_to_matrix(good[-1][1].pose)
                        T[:3, 3] = P.mean(0)
                        return T, f'perception ({len(good)} detections)'
                    self.get_logger().info('detections not yet consistent - re-observing',
                                           throttle_duration_sec=2.0)
                time.sleep(0.2)
            raise MissionFailed('perception: no consistent detection')
        x, y, z, yaw = self.known_object
        return xyzyaw_to_matrix(x, y, z, yaw), 'known'

    # ================================================================ collision scene
    def build_scene(self, face_range, surface_z_arm):
        """Collision boxes in the ARM BASE frame: chassis, LiDAR, mast and the counter."""
        cc = self.arm.checker
        for n in list(cc.boxes):
            cc.remove_box(n)
        T_arm_base = self.lookup(self.arm_frame, self.base_frame)
        chassis = T_arm_base.copy()
        chassis[:3, 3] += chassis[:3, :3] @ np.array([0, 0, -0.0156235])
        cc.set_box(Box('chassis', (0.331118, 0.270, 0.081247), chassis))
        cc.set_box(Box('pedestal', (0.10, 0.10, 0.30378),
                       self.lookup(self.arm_frame, 'arm_mount')))
        T_arm_lidar = self.lookup(self.arm_frame, self.lidar_frame)
        cc.set_box(Box('lidar', (0.09, 0.09, 0.06), T_arm_lidar))
        try:
            T_arm_mast = self.lookup(self.arm_frame, 'camera_mast_link', 0.5)
            m = T_arm_mast.copy()
            m[:3, 3] += m[:3, :3] @ np.array([0, 0, 0.225])
            cc.set_box(Box('mast', (0.04, 0.04, 0.45), m))
        except MissionFailed:
            pass
        face_x = T_arm_lidar[0, 3] + face_range
        cc.set_box(box_at('counter', (0.60, 1.00, 0.40),
                          (face_x + 0.30, T_arm_lidar[1, 3], surface_z_arm - 0.20)))
        return face_x

    # ================================================================ manipulation
    def grasp(self, face_range):
        self.wait_stopped()
        if self.object_source == 'perception':
            ok, msg = self.arm.move_joints([self.observe], speed=0.5, check_collisions=False)
            if not ok:
                raise MissionFailed(f'cannot move to observe pose: {msg}')
            time.sleep(0.5)
        T_map_obj, src = self.object_in_map()
        T_map_arm = self.lookup(self.map_frame, self.arm_frame)
        T_arm_obj = np.linalg.inv(T_map_arm) @ T_map_obj
        p = T_arm_obj[:3, 3]
        yaw = yaw_of(T_arm_obj)
        self.report['object_in_arm_frame'] = p.tolist()
        self.get_logger().info(f'object ({src}) in arm frame: {np.round(p, 3)}, yaw {math.degrees(yaw):.0f} deg')
        self.build_scene(face_range, p[2] - self.obj_size[2] / 2)
        self.arm.checker.set_box(box_at('object', self.obj_size, p, yaw))
        planner = GraspPlanner(self.arm.chain, self.arm.checker, self.cfg, self.arm.jaw_geometry)
        def fresh_cube_pose():
            reading = self.gt_obj
            if reading is not None and time.monotonic() - reading[0] < 2.0:
                return reading[1][:3, 3].copy()
            return None

        cube_before = None

        def before_close():
            cube_now = fresh_cube_pose()
            if cube_before is None or cube_now is None:
                return True, ''
            shift = float(np.linalg.norm(cube_now - cube_before))
            return shift < 0.004, f'cube moved {shift * 1000:.1f} mm before the jaws closed'


        def pre_attach():
            tool = self.arm.fk()[:3, 3]
            d = float(np.linalg.norm(tool - p))
            return d < 0.03, f'tool-object distance {d * 1000:.0f} mm'

        def verify():
            if cube_before is not None and fresh_cube_pose() is not None:
                time.sleep(0.3)
                dz = self.gt_obj[1][2, 3] - cube_before[2]
                return dz > 0.02, f'object rose {dz * 1000:.0f} mm (ground truth)'
            if not self.cfg.use_attach:
                g = self.arm.gripper_position()
                return (g is not None and g > self.cfg.gripper_closed + 0.05,
                        f'gripper stalled at {g:.3f} rad')
            return True, 'not verifiable (virtual grasp, no ground truth) - assumed'

        last = ''
        for attempt in range(self.grasp_retries + 1):
            self.check_cancel()
            plan = planner.pick_only(p, yaw, self.obj_size, self.arm.joint_positions(), stow=self.stow)
            if not plan.ok:
                raise MissionFailed(f'grasp planning failed: {plan.message}')
            cube_before = fresh_cube_pose()
            ok, msg = execute_plan(self.arm, plan, self.get_logger(), verify, pre_attach,
                                   should_abort=lambda: self.cancel_requested,
                                   before_close=before_close)
            if ok:
                self.holding = True
                self.report['grasp_attempts'] = attempt + 1
                return
            last = msg
            self.get_logger().warning(f'grasp attempt {attempt + 1} failed: {msg}')
            self.arm.detach()
            self.arm.move_gripper(self.cfg.gripper_open)
            self.arm.move_joints([self.stow], speed=0.5, check_collisions=False)
            if self.object_source != 'known':
                T_map_obj, src = self.object_in_map()      # re-observe
                T_arm_obj = np.linalg.inv(T_map_arm) @ T_map_obj
                p, yaw = T_arm_obj[:3, 3], yaw_of(T_arm_obj)
                self.arm.checker.set_box(box_at('object', self.obj_size, p, yaw))
        raise MissionFailed(f'grasp failed after retries: {last}')

    def place(self, face_range, surface_height, marker_xy=None):
        self.wait_stopped()
        T_map_arm = self.lookup(self.map_frame, self.arm_frame)
        T_world_arm = None
        if marker_xy is not None:
            T_world_arm = self.world_from_map() @ T_map_arm
            target = (np.linalg.inv(T_world_arm) @ np.r_[marker_xy, surface_height, 1.0])[:3]
            self.build_scene(face_range, target[2])
            self.get_logger().info(f'drop marker in arm frame: {np.round(target, 3)}')
        else:
            surface_z_arm = surface_height - T_map_arm[2, 3]
            face_x = self.build_scene(face_range, surface_z_arm)
            target = np.array([face_x + self.place_depth, self.place_lateral, surface_z_arm])
            if self.gt_robot is not None and time.monotonic() - self.gt_robot[0] < 2.0:
                T_world_arm = self.world_from_map() @ T_map_arm
        planner = GraspPlanner(self.arm.chain, self.arm.checker, self.cfg)
        plan = planner.place_only(target, 0.0, self.obj_size, self.arm.joint_positions())
        if not plan.ok:
            raise MissionFailed(f'place planning failed: {plan.message}')
        ok, msg = execute_plan(self.arm, plan, self.get_logger(),
                               should_abort=lambda: self.cancel_requested)
        if not ok:
            raise MissionFailed(f'place failed: {msg}')
        self.holding = False
        T_place_map = T_map_arm @ np.r_[target + [0, 0, self.obj_size[2] / 2], 1.0]
        self.report['place_target_map'] = T_place_map[:3].tolist()
        time.sleep(1.0)
        if T_world_arm is not None and self.gt_obj is not None and time.monotonic() - self.gt_obj[0] < 2.0:
            target_world = T_world_arm @ np.r_[target, 1.0]
            err = float(np.linalg.norm(self.gt_obj[1][:2, 3] - target_world[:2]))
            self.report['placement_error_xy_m'] = err
            self.get_logger().info(f'placement error (ground truth): {err * 1000:.1f} mm')
        return T_place_map[:3]

    # ================================================================ main
    def failsafe(self, reason):
        self.set_state('FAILSAFE', reason)
        try:
            if self.nav_goal is not None:
                self.nav_goal.cancel_goal_async()
            self.arm.cancel_all()
            self.stop_base()
            # keep the object if holding it; never open the gripper here
            self.cancel_requested = False
            q = self.arm.joint_positions()
            if q is not None and np.max(np.abs(q - self.stow)) > 0.15:
                self.arm.move_joints([self.stow], speed=0.3, check_collisions=False)
            if self.docked:
                self.drive_straight(-self.undock_distance, 0.08)
                self.docked = False
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'failsafe incomplete: {e}')

    def run(self):
        self.running = True
        t_start = time.monotonic()
        self.report = dict(start=datetime.now().isoformat(), states=[], nav_attempts={},
                           object_source=self.object_source)
        outcome = 'FAILED'

        def step(name, fn, *a, info=''):
            self.set_state(name, info)
            t0 = time.monotonic()
            r = fn(*a)
            self.report['states'].append(dict(state=name, duration=round(time.monotonic() - t0, 2)))
            return r
        try:
            step('INITIALIZE', self.initialize)
            if self.explore_first:
                step('EXPLORE', self.wait_exploration)
            for cycle in range(self.repeat):
                # even cycles: pickup -> dropoff; odd cycles bring the object back
                pick_st, drop_st, drop_h = (self.pickup_station, self.dropoff_station, self.drop_height) \
                    if cycle % 2 == 0 else (self.dropoff_station, self.pickup_station,
                                            self.pickup_height)
                step('SELECT_OBJECT', lambda: None, info=f'cycle {cycle + 1}/{self.repeat}')
                step('NAVIGATE_TO_PICKUP', self.navigate, pick_st, f'pickup{cycle}')
                face = step('DOCK', self.dock)
                step('VERIFY_STOPPED', self.wait_stopped)
                step('GRASP', self.grasp, face)
                step('UNDOCK', self.undock)
                step('NAVIGATE_TO_DROPOFF', self.navigate, drop_st, f'dropoff{cycle}')
                face = step('DOCK', self.dock)
                step('VERIFY_STOPPED', self.wait_stopped)
                marker = self.drop_marker_xy if self.object_source == 'ground_truth' and cycle % 2 == 0 else None
                placed = step('PLACE', self.place, face, drop_h, marker)
                step('UNDOCK', self.undock)
                if self.object_source == 'known':     # next cycle starts where we put it
                    self.known_object = [placed[0], placed[1], placed[2],
                                         yaw_of(self.lookup(self.map_frame, self.base_frame))]
            outcome = 'SUCCESS'
            self.set_state('SUCCESS')
        except MissionFailed as e:
            self.report['failure'] = str(e)
            self.get_logger().error(f'mission failed: {e}')
            self.failsafe(str(e))
            self.set_state('FAILED', str(e))
        except Exception as e:  # noqa: BLE001
            self.report['failure'] = f'unexpected: {e!r}'
            self.get_logger().error(f'unexpected error: {e!r}')
            self.failsafe(repr(e))
            self.set_state('FAILED', repr(e))
        finally:
            self.report.update(outcome=outcome, total_time=round(time.monotonic() - t_start, 1),
                               holding_object=self.holding)
            out = os.path.expanduser('~/.ros/mission_logs')
            os.makedirs(out, exist_ok=True)
            path = os.path.join(out, f'mission_{datetime.now():%Y%m%d_%H%M%S_%f}.json')
            with open(path, 'w') as f:
                json.dump(self.report, f, indent=2, default=float)
            self.get_logger().info(f'mission {outcome} in {self.report["total_time"]} s - report {path}')
            self.running = False

    def initialize(self):
        if not self.arm.wait_ready(120.0):
            raise MissionFailed('arm not ready (controllers/joint states)')
        self.arm.detach()
        self.arm.planner_home = self.stow
        if not self.nav.wait_for_server(timeout_sec=120.0):
            raise MissionFailed('Nav2 navigate_to_pose not available')
        self.lookup(self.map_frame, self.base_frame, timeout=60.0)
        t0 = time.monotonic()
        while (self.scan is None or self.odom is None) and time.monotonic() - t0 < 30:
            time.sleep(0.1)
        if self.scan is None or self.odom is None:
            raise MissionFailed('no /scan or /odom')
        ok, msg = self.arm.move_gripper(self.cfg.gripper_open)
        self.ensure_stowed()

    def wait_exploration(self):
        t0 = time.monotonic()
        while not self.explored:
            self.check_cancel()
            if time.monotonic() - t0 > self.explore_timeout:
                self.get_logger().warning('exploration timeout - continuing with the current map')
                return
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = MissionCoordinator()
    ex, _ = spin_in_background(node)
    try:
        if node.autostart:
            node.run()
        while rclpy.ok():
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_base()
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
