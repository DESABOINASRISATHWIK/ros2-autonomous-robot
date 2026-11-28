"""Phase E - static/dynamic tipping check of the mobile manipulator.

    ros2 run mobile_manipulator_bringup stability_report [--urdf expanded.urdf] [--payload 0.05]
    (default: expands mobile_manipulator.urdf.xacro with the installed xacro)

For the stowed pose and a sweep of arm configurations covering the
reachable workspace (+ payload at the tool) it computes the whole-robot
centre of mass from the URDF masses and reports
  * static margin: distance from the CoM ground projection to the edge of
    the support polygon (wheel contact points)
  * maximum braking deceleration before tipping forward: a_max = g * margin_x / h_com
Writes nothing; prints a table. Exit code 1 if any margin < 5 cm.
"""
import argparse
import os
import subprocess
import sys

import xml.etree.ElementTree as ET

import numpy as np

from so101_manipulation.kinematics import ARM_JOINTS, parse_urdf_joints


def expand_default():
    from ament_index_python.packages import get_package_share_directory
    x = os.path.join(get_package_share_directory('four_wheel_robot_description'), 'urdf',
                     'mobile_manipulator.urdf.xacro')
    return subprocess.check_output(['xacro', x]).decode()


class MassModel:
    def __init__(self, urdf):
        root = ET.fromstring(urdf)
        self.joints = parse_urdf_joints(urdf)
        self.by_child = {j.child: j for j in self.joints.values()}
        self.links = {}
        for lk in root.findall("link"):
            i = lk.find("inertial")
            if i is None:
                continue
            o = i.find('origin')
            xyz = np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()])
            self.links[lk.get("name")] = (float(i.find('mass').get('value')), xyz)
        self.root = (set(self.links) | {j.parent for j in self.joints.values()}) - set(self.by_child)

    def link_tf(self, link, q):
        T = np.eye(4)
        while link in self.by_child:
            j = self.by_child[link]
            T = j.local_tf(q.get(j.name, 0.0)) @ T
            link = j.parent
        return T

    def com(self, q, payload=0.0, tool='gripper_frame_link'):
        m_tot, c = 0.0, np.zeros(3)
        for name, (m, xyz) in self.links.items():
            p = self.link_tf(name, q) @ np.r_[xyz, 1.0]
            m_tot += m
            c += m * p[:3]
        if payload > 0:
            p = self.link_tf(tool, q)[:3, 3]
            m_tot += payload
            c += payload * p
        return c / m_tot, m_tot


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--urdf', help='expanded URDF file (default: run xacro on the installed model)')
    ap.add_argument('--payload', type=float, default=0.05)
    ap.add_argument('--ground_z', type=float, help='override ground height in base_link [m]')
    a, _ = ap.parse_known_args(argv)
    urdf = open(a.urdf).read() if a.urdf else expand_default()
    mm = MassModel(urdf)
    wheels = [n for n in mm.joints if n.endswith('_wheel_joint')]
    contacts = np.array([mm.joints[n].origin[:2, 3] for n in wheels])
    xmin, xmax = contacts[:, 0].min(), contacts[:, 0].max()
    ymin, ymax = contacts[:, 1].min(), contacts[:, 1].max()
    ground_z = -mm.joints["base_link_joint"].origin[2, 3] if a.ground_z is None else a.ground_z
    g = 9.81
    rng = np.random.default_rng(0)
    configs = {'stow': [0.0, -1.70, 1.60, 0.80, 0.0], 'zero(stretched fwd)': [0.0] * 5,
               'pan +1.9 stretched': [1.9, 0.0, 0.0, 0.0, 0.0], 'pan -1.9 stretched': [-1.9, 0.0, 0.0, 0.0, 0.0]}
    j = mm.joints
    lo = np.array([j[n].lower for n in ARM_JOINTS])
    hi = np.array([j[n].upper for n in ARM_JOINTS])
    worst = (np.inf, None)
    print(f'support polygon x [{xmin:.2f}, {xmax:.2f}]  y [{ymin:.2f}, {ymax:.2f}] (base_link, wheel contacts)')
    print(f'{"config":22s} {"mass":>6s} {"CoM x":>7s} {"CoM y":>7s} {"CoM h":>7s} {"margin":>7s} {"a_tip_fwd":>9s}')
    samples = list(configs.items()) + [(f'random{i}', rng.uniform(lo, hi)) for i in range(300)]
    for name, qv in samples:
        q = dict(zip(ARM_JOINTS, qv))
        c, m = mm.com(q, a.payload)
        margin = min(c[0] - xmin, xmax - c[0], c[1] - ymin, ymax - c[1])
        h = c[2] - ground_z
        a_tip = g * (xmax - c[0]) / h
        if margin < worst[0]:
            worst = (margin, name)
        if not name.startswith('random'):
            print(f'{name:22s} {m:6.2f} {c[0]:7.3f} {c[1]:7.3f} {h:7.3f} {margin:7.3f} {a_tip:7.1f} m/s2')
    print(f'worst static margin over 300 random arm poses (+{a.payload} kg payload): '
          f'{worst[0]:.3f} m ({worst[1]})')
    ok = worst[0] > 0.05
    print('STABLE' if ok else 'WARNING: margin < 5 cm')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
