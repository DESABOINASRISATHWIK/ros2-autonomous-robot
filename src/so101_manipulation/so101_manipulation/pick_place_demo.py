"""Phase C3 - standalone known-pose pick-and-place with the SO-101.

    ros2 launch so101_manipulation pick_place_demo.launch.py
    (or) ros2 run so101_manipulation pick_place_demo --ros-args -p use_sim_time:=true -p trials:=5

Object and place poses are given in the ARM BASE frame (arm_base_link).
If /model/<object>/pose (Gazebo PosePublisher, bridged) is available the
true cube pose is used as the "known" pose and as ground truth for
grasp verification and placement error; otherwise the parameters are used.

Repeated trials alternate A->B, B->A so the cube never needs resetting.
Each trial records success/failure reason, placement error and duration
to ~/.ros/so101_tests/pick_place_<timestamp>.json
"""
from __future__ import annotations

import json
import os
import sys
import time
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from .arm_interface import ArmInterface, spin_in_background
from .collision import box_at
from .executor import execute_plan
from .grasp_planner import GraspConfig, GraspPlanner
from .kinematics import matrix_from_quat, matrix_to_rpy


class PickPlaceDemo(Node):
    def __init__(self):
        super().__init__('so101_pick_place_demo')
        d = self.declare_parameter
        self.obj_pos = np.array(d('object_position', [0.25, 0.0, 0.02]).value, float)
        self.obj_yaw = float(d('object_yaw', 0.0).value)
        self.obj_size = np.array(d('object_size', [0.04, 0.04, 0.04]).value, float)
        self.place_pos = np.array(d('place_position', [0.15, 0.18, 0.0]).value, float)
        self.place_yaw = float(d('place_yaw', 0.0).value)
        self.trials = int(d('trials', 1).value)
        self.object_name = d('object_name', 'test_cube').value
        self.use_gt = bool(d('use_ground_truth_pose', True).value)
        self.mount = np.array(d('arm_mount_xyz', [0.0, 0.0, 0.40]).value, float)   # world -> arm base
        self.table_c = d('table_center', [0.15, 0.0, -0.21]).value
        self.table_s = d('table_size', [0.70, 0.80, 0.42]).value
        self.cfg = GraspConfig(
            gripper_open=float(d('gripper_open', GraspConfig.gripper_open).value),
            gripper_closed=float(d('gripper_closed', 0.0).value),
            use_attach=bool(d('use_attach', True).value),
            home=list(d('home', [0.0, -1.70, 1.60, 0.80, 0.0]).value))
        self.arm = ArmInterface(self)
        self.gt_pose = None
        self.create_subscription(PoseStamped, f'/model/{self.object_name}/pose', self._on_gt, 10)

    def _on_gt(self, msg: PoseStamped):
        p, o = msg.pose.position, msg.pose.orientation
        self.gt_pose = (np.array([p.x, p.y, p.z]) - self.mount,
                        matrix_to_rpy(matrix_from_quat(o.x, o.y, o.z, o.w))[2], time.monotonic())

    def object_pose(self):
        if self.use_gt and self.gt_pose and time.monotonic() - self.gt_pose[2] < 2.0:
            return self.gt_pose[0].copy(), self.gt_pose[1], 'ground-truth'
        return None, None, 'parameter'

    def run(self) -> bool:
        log, arm = self.get_logger(), self.arm
        if not arm.wait_ready(90.0):
            return False
        arm.detach()        # make sure no stale virtual grasp exists
        arm.planner_home = np.asarray(self.cfg.home, float)
        arm.checker.set_box(box_at('table', self.table_s, self.table_c))
        planner = GraspPlanner(arm.chain, arm.checker, self.cfg)
        ok, msg = arm.move_gripper(self.cfg.gripper_open)
        ok, msg = arm.move_joints([self.cfg.home], speed=0.5)
        log.info(f'home: {ok} {msg}')
        time.sleep(1.0)

        a, b = self.obj_pos.copy(), self.place_pos.copy()
        records = []
        for k in range(self.trials):
            src_param = a if k % 2 == 0 else b + [0, 0, self.obj_size[2] / 2]
            dst = b if k % 2 == 0 else a - [0, 0, self.obj_size[2] / 2]
            gt, gt_yaw, src = self.object_pose()
            obj = gt if gt is not None else src_param
            yaw = gt_yaw if gt is not None else self.obj_yaw
            log.info(f'--- trial {k + 1}/{self.trials}: object at {np.round(obj, 3)} ({src}), '
                     f'place at {np.round(dst, 3)}')
            arm.checker.set_box(box_at('object', self.obj_size, obj, yaw))
            t0 = time.monotonic()
            plan = planner.plan(obj, yaw, self.obj_size, dst, self.place_yaw, arm.joint_positions())
            rec = dict(trial=k + 1, object=obj.tolist(), place=dst.tolist(), pose_source=src)
            if not plan.ok:
                rec.update(success=False, reason='planning: ' + plan.message)
                log.error(rec['reason'])
                records.append(rec)
                continue
            z_before = obj[2]

            def verify():
                if self.use_gt and self.gt_pose:
                    time.sleep(0.3)
                    dz = self.gt_pose[0][2] - z_before
                    return dz > 0.5 * self.cfg.lift_height, f'object rose {dz * 1000:.0f} mm'
                g = arm.gripper_position()
                return (g is not None and g > self.cfg.gripper_closed + 0.05,
                        f'gripper at {g:.3f} (closed cmd {self.cfg.gripper_closed})')
            ok, msg = execute_plan(arm, plan, log, verify)
            rec.update(success=ok, reason=msg, duration=time.monotonic() - t0)
            time.sleep(1.0)
            if self.gt_pose:
                final = self.gt_pose[0]
                target_c = dst + [0, 0, self.obj_size[2] / 2]
                rec['placement_error_xy_mm'] = float(np.linalg.norm(final[:2] - target_c[:2]) * 1000)
                rec['final_object'] = final.tolist()
                log.info(f'placement error {rec["placement_error_xy_mm"]:.1f} mm')
            if not ok:
                log.error(f'trial failed: {msg}; recovering')
                arm.detach()
                arm.move_gripper(self.cfg.gripper_open)
                arm.move_joints([self.cfg.home], speed=0.5)
            records.append(rec)

        n_ok = sum(r['success'] for r in records)
        out = os.path.expanduser('~/.ros/so101_tests')
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, f'pick_place_{datetime.now():%Y%m%d_%H%M%S_%f}.json')
        with open(path, 'w') as f:
            json.dump(dict(success_rate=n_ok / max(1, len(records)), trials=records), f, indent=2)
        log.info(f'==== {n_ok}/{len(records)} successful - {path}')
        return n_ok == len(records)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceDemo()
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
