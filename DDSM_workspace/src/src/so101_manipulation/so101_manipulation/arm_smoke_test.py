"""Phase A2 - command and verify every SO-101 joint in simulation.

    ros2 run so101_manipulation arm_smoke_test --ros-args -p use_sim_time:=true

For each arm joint: move +delta, back, -delta, back (small, safe moves around
the current/home pose) while sampling /joint_states at 100 Hz, then report
  * final tracking error         |q_cmd - q_meas| at the end of the move
  * overshoot                     beyond the commanded step [% of step]
  * settling time                 until |error| < 2% of step (or 0.01 rad)
  * direction check               measured motion has the commanded sign
Then gripper open/close, a deliberately out-of-limit request (must be
rejected client-side), and a cancel test (long move cancelled mid-way:
the joint must stop short of the target).

Results: printed table + CSV of all samples + JSON summary in
~/.ros/so101_tests/<timestamp>/. Exit code 0 only if every check passes.
"""
from __future__ import annotations

import json
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.node import Node

from .arm_interface import ArmInterface, spin_in_background
from .kinematics import ARM_JOINTS


class Recorder:
    def __init__(self, arm: ArmInterface, rate: float = 100.0):
        self.arm, self.dt = arm, 1.0 / rate
        self.rows, self._run = [], False

    def start(self):
        self.rows, self._run = [], True
        self.t0 = time.monotonic()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._run:
            q = self.arm.joint_positions(ARM_JOINTS + ['gripper'])
            if q is not None:
                self.rows.append([time.monotonic() - self.t0] + list(q))
            time.sleep(self.dt)

    def stop(self) -> np.ndarray:
        self._run = False
        time.sleep(2 * self.dt)
        return np.array(self.rows) if self.rows else np.zeros((0, 7))


def step_metrics(t, q, q0, q1, t_cmd_end):
    step = q1 - q0
    err_final = abs(q[-1] - q1)
    if abs(step) < 1e-6:
        return dict(final_error=err_final, overshoot_pct=0.0, settling_time=0.0, direction_ok=True)
    over = max(0.0, np.max((q - q1) * np.sign(step)))
    band = max(0.02 * abs(step), 0.01)
    outside = np.where(np.abs(q - q1) > band)[0]
    settle = float(t[outside[-1]] if len(outside) else 0.0)
    moved = q[np.argmax(np.abs(q - q0))] - q0
    return dict(final_error=float(err_final), overshoot_pct=float(100 * over / abs(step)),
                settling_time=settle, settle_after_cmd_end=float(settle - t_cmd_end),
                direction_ok=bool(np.sign(moved) == np.sign(step) and abs(moved) > 0.5 * abs(step)))


class SmokeTest(Node):
    def __init__(self):
        super().__init__('so101_arm_smoke_test')
        self.delta = float(self.declare_parameter('delta', 0.25).value)
        self.tol = float(self.declare_parameter('final_tolerance', 0.03).value)
        self.go_home = bool(self.declare_parameter('start_from_home', True).value)
        self.home = list(self.declare_parameter('home', [0.0, -1.0, 1.0, 0.5, 0.0]).value)
        out = self.declare_parameter('output_dir', os.path.expanduser('~/.ros/so101_tests')).value
        self.out_dir = os.path.join(out, datetime.now().strftime('%Y%m%d_%H%M%S'))
        self.arm = ArmInterface(self)

    def run(self) -> bool:
        arm, log = self.arm, self.get_logger()
        if not arm.wait_ready(60.0):
            return False
        os.makedirs(self.out_dir, exist_ok=True)
        results, all_ok = {'joints': {}, 'checks': {}}, True
        rec = Recorder(arm)

        if self.go_home:
            ok, msg = arm.move_joints([self.home], speed=0.5, check_collisions=False)
            log.info(f'home: {ok} {msg}')
            if not ok:
                return False
        base = arm.joint_positions()

        for j, name in enumerate(ARM_JOINTS):
            jr = []
            for sgn in (+1, -1):
                q0 = base.copy()
                q1 = base.copy()
                q1[j] = np.clip(base[j] + sgn * self.delta, arm.chain.lower[j] + 0.05, arm.chain.upper[j] - 0.05)
                rec.start()
                t_start = time.monotonic()
                ok, msg = arm.move_joints([q1], check_collisions=False)
                t_cmd = time.monotonic() - t_start
                time.sleep(1.0)
                data = rec.stop()
                m = step_metrics(data[:, 0], data[:, 1 + j], q0[j], q1[j], t_cmd) if len(data) else {}
                m.update(ok=ok, msg=msg, target=float(q1[j]))
                passed = ok and m.get('direction_ok') and m.get('final_error', 1) < self.tol
                m['pass'] = bool(passed)
                all_ok &= bool(passed)
                jr.append(m)
                np.savetxt(os.path.join(self.out_dir, f'{name}_{"pos" if sgn > 0 else "neg"}.csv'), data,
                           delimiter=',', header='t,' + ','.join(ARM_JOINTS + ['gripper']), comments='')
                arm.move_joints([base], check_collisions=False)
                log.info(f'{name:14s} {"+" if sgn > 0 else "-"}{self.delta:.2f}: '
                         f'err={m.get("final_error", float("nan")):.4f} rad '
                         f'overshoot={m.get("overshoot_pct", float("nan")):.1f}% '
                         f'settle={m.get("settling_time", float("nan")):.2f}s '
                         f'dir_ok={m.get("direction_ok")} -> {"PASS" if passed else "FAIL"} ({msg})')
            results['joints'][name] = jr

        # gripper
        g = {}
        for label, cmd in (('open', 1.0), ('close', 0.0), ('open_again', 1.0)):
            ok, msg = arm.move_gripper(cmd)
            time.sleep(0.5)
            meas = arm.gripper_position()
            g[label] = dict(cmd=cmd, measured=meas, ok=ok, msg=msg)
            log.info(f'gripper {label}: cmd={cmd:.2f} meas={meas} ({msg})')
        results['checks']['gripper'] = g
        g_ok = all(v['ok'] and v['measured'] is not None and abs(v['measured'] - v['cmd']) < 0.1 for v in g.values())
        all_ok &= g_ok

        # joint-limit enforcement (client side)
        bad = base.copy()
        bad[1] = arm.chain.upper[1] + 0.5
        ok, msg = arm.move_joints([bad], check_collisions=False)
        results['checks']['limit_rejected'] = dict(rejected=not ok, msg=msg)
        log.info(f'out-of-limit request rejected: {not ok} ({msg})')
        all_ok &= not ok

        # cancel test: start a slow long move on shoulder_pan, cancel after 1 s
        target = base.copy()
        target[0] = np.clip(base[0] + 1.2, arm.chain.lower[0], arm.chain.upper[0])
        res = {}

        def mover():
            res['r'] = arm.move_joints([target], speed=0.2, check_collisions=False)
        th = threading.Thread(target=mover)
        th.start()
        time.sleep(1.5)
        arm.cancel_all()
        th.join(30)
        time.sleep(1.0)
        q_after = arm.joint_positions()
        stopped_short = abs(q_after[0] - target[0]) > 0.2
        results['checks']['cancel'] = dict(result=str(res.get('r')), stopped_short=bool(stopped_short),
                                           pan_after=float(q_after[0]), target=float(target[0]))
        log.info(f'cancel: stopped short of target = {stopped_short} (pan={q_after[0]:.3f}, target={target[0]:.3f})')
        all_ok &= stopped_short
        arm.move_joints([base], check_collisions=False)

        results['pass'] = bool(all_ok)
        with open(os.path.join(self.out_dir, 'summary.json'), 'w') as f:
            json.dump(results, f, indent=2, default=float)
        log.info(f'==== SMOKE TEST {"PASSED" if all_ok else "FAILED"} - results in {self.out_dir}')
        return all_ok


def main(args=None):
    rclpy.init(args=args)
    node = SmokeTest()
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
