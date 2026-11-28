"""Phase D - validate /odom against Gazebo ground truth and calibrate the
skid-steer effective wheel separation.

    ros2 run mobile_manipulator_bringup odom_calibration --ros-args -p use_sim_time:=true
       [-p distance:=2.0 -p speed:=0.2 -p turns:=1.0 -p yaw_rate:=0.4
        -p current_wheel_separation:=0.46]

Needs free space of ~distance metres ahead and room to spin (run it in an
empty world or at the spawn point of slam.world). Do NOT run Nav2 or the
explorer at the same time (they also publish /cmd_vel).

Tests (each: odometry delta vs ground-truth delta):
  1. straight line forward `distance` m      -> linear scale error
  2. spin in place `turns` x 360 deg         -> yaw scale error
  3. combined arc (v and w)                  -> end-point error
The DiffDrive plugin integrates yaw with the SAME separation it uses to
convert commands, so   W_effective = W_current * (odom_yaw / true_yaw).
Ground truth: /ground_truth/robot_pose (bridged gz PosePublisher).
Writes ~/.ros/odom_calibration_<time>.json
"""
import json
import math
import os
import sys
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .geom import pose_to_matrix, wrap, yaw_of
from so101_manipulation.arm_interface import spin_in_background


class OdomCalibration(Node):
    def __init__(self):
        super().__init__('odom_calibration')
        d = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.distance = float(d('distance', 2.0))
        self.speed = float(d('speed', 0.2))
        self.turns = float(d('turns', 1.0))
        self.yaw_rate = float(d('yaw_rate', 0.4))
        self.w_cur = float(d('current_wheel_separation', 0.46))
        self.odom = self.gt = None
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 50)
        self.create_subscription(PoseStamped, '/ground_truth/robot_pose', lambda m: setattr(self, 'gt', m), 50)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def poses(self):
        To = pose_to_matrix(self.odom.pose.pose)
        Tg = pose_to_matrix(self.gt.pose)
        return To, Tg

    def drive(self, v, w, duration):
        """Publish (v, w) for duration (sim-time aware), accumulating unwrapped yaw."""
        acc_o = acc_g = 0.0
        To, Tg = self.poses()
        yo, yg = yaw_of(To), yaw_of(Tg)
        t_end = self.get_clock().now().nanoseconds * 1e-9 + duration
        while self.get_clock().now().nanoseconds * 1e-9 < t_end:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.pub.publish(cmd)
            time.sleep(0.02)
            To2, Tg2 = self.poses()
            acc_o += wrap(yaw_of(To2) - yo)
            acc_g += wrap(yaw_of(Tg2) - yg)
            yo, yg = yaw_of(To2), yaw_of(Tg2)
        for _ in range(10):
            self.pub.publish(Twist())
            time.sleep(0.05)
        time.sleep(1.5)
        return acc_o, acc_g

    def run(self):
        log = self.get_logger()
        t0 = time.monotonic()
        while (self.odom is None or self.gt is None) and time.monotonic() - t0 < 30:
            time.sleep(0.1)
        if self.odom is None or self.gt is None:
            log.error('need /odom and /ground_truth/robot_pose (bridge the gz PosePublisher)')
            return False
        res = {}
        # 1. straight line
        To0, Tg0 = self.poses()
        self.drive(self.speed, 0.0, self.distance / self.speed)
        To1, Tg1 = self.poses()
        d_odom = math.dist(To0[:2, 3], To1[:2, 3])
        d_true = math.dist(Tg0[:2, 3], Tg1[:2, 3])
        res['straight'] = dict(odom_m=d_odom, true_m=d_true, scale_error_pct=100 * (d_odom - d_true) / max(d_true, 1e-6))
        log.info(f'straight: odom {d_odom:.3f} m vs true {d_true:.3f} m')
        # 2. spin
        yo, yg = self.drive(0.0, self.yaw_rate, self.turns * 2 * math.pi / self.yaw_rate)
        w_eff = self.w_cur * yo / yg if abs(yg) > 1e-3 else float('nan')
        res['spin'] = dict(odom_deg=math.degrees(yo), true_deg=math.degrees(yg),
                           yaw_scale_error_pct=100 * (yo - yg) / max(abs(yg), 1e-6),
                           commanded_deg=math.degrees(self.turns * 2 * math.pi),
                           suggested_wheel_separation=w_eff)
        log.info(f'spin: odom {math.degrees(yo):.1f} deg vs true {math.degrees(yg):.1f} deg '
                 f'-> suggested wheel_separation_effective = {w_eff:.3f} m (current {self.w_cur})')
        # 3. arc
        To0, Tg0 = self.poses()
        self.drive(self.speed, self.yaw_rate / 2, 8.0)
        To1, Tg1 = self.poses()
        rel_o = (pose_inv(To0) @ To1)[:2, 3]
        rel_g = (pose_inv(Tg0) @ Tg1)[:2, 3]
        res['arc'] = dict(odom_rel=rel_o.tolist(), true_rel=rel_g.tolist(),
                          end_point_error_m=float(math.dist(rel_o, rel_g)))
        log.info(f'arc: end-point error {res["arc"]["end_point_error_m"]:.3f} m')
        path = os.path.expanduser(f'~/.ros/odom_calibration_{datetime.now():%Y%m%d_%H%M%S_%f}.json')
        with open(path, 'w') as f:
            json.dump(res, f, indent=2, default=float)
        log.info(f'written {path}. Put the suggested value in robot_properties.xacro '
                 '(wheel_separation_effective) and re-run to confirm (<2% yaw error).')
        return True


def pose_inv(T):
    import numpy as np
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def main(args=None):
    rclpy.init(args=args)
    node = OdomCalibration()
    ex, _ = spin_in_background(node)
    try:
        ok = node.run()
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
