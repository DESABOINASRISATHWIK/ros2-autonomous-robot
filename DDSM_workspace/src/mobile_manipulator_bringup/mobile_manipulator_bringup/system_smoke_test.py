"""Phase H - scripted smoke test of the running simulation.

    ros2 run mobile_manipulator_bringup system_smoke_test --ros-args -p use_sim_time:=true
        [-p profile:=mobile_manipulator|base|arm]

Checks (PASS/FAIL table, exit code = number of failures):
  topics    /clock /scan /odom /joint_states (wheel + arm joints) /map /camera/*
  TF        map->odom->base_link, base_link->lidar_link, base_link->arm_base_link
            ->gripper_frame_link, base_link->camera_optical_link
  control   controller_manager lists joint_state_broadcaster, arm_controller,
            gripper_controller as 'active'
  actions   navigate_to_pose, arm/gripper follow_joint_trajectory
"""
import sys
import threading
import time

import rclpy
import rclpy.time
import rclpy.duration
import tf2_ros
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, JointState, LaserScan

from so101_manipulation.arm_interface import spin_in_background

PROFILES = {
    'base': dict(arm=False, camera=False, nav=True),
    'arm': dict(arm=True, camera=False, nav=False),
    'mobile_manipulator': dict(arm=True, camera=True, nav=True),
}


class SmokeTest(Node):
    def __init__(self):
        super().__init__('system_smoke_test')
        self.profile = PROFILES[self.declare_parameter('profile', 'mobile_manipulator').value]
        self.timeout = float(self.declare_parameter('timeout', 15.0).value)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.seen = {}
        self.joint_names = set()
        self.lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        subs = [('/clock', Clock, 10), ('/odom', Odometry, 10), ('/joint_states', JointState, 50)]
        if self.profile['nav']:
            subs += [('/scan', LaserScan, qos_profile_sensor_data), ('/map', OccupancyGrid, latched)]
        if self.profile['camera']:
            subs += [('/camera/image', Image, qos_profile_sensor_data),
                     ('/camera/depth_image', Image, qos_profile_sensor_data)]
        if not self.profile['nav']:
            subs = [s for s in subs if s[0] != '/odom']
        for topic, typ, qos in subs:
            self.create_subscription(typ, topic, lambda m, t=topic: self._seen(t, m), qos)

    def _seen(self, topic, msg):
        with self.lock:
            e = self.seen.setdefault(topic, [0, time.monotonic()])
            e[0] += 1
            if topic == '/joint_states':
                self.joint_names.update(msg.name)

    def run(self):
        log = self.get_logger()
        res = []
        time.sleep(self.timeout)
        with self.lock:
            for topic in sorted(set(t for t, *_ in self._expected_topics())):
                n, t0 = self.seen.get(topic, [0, time.monotonic()])
                rate = n / max(1e-3, time.monotonic() - t0)
                res.append((f'topic {topic}', n > 0, f'{n} msgs, ~{rate:.1f} Hz'))
        need = set()
        if self.profile['arm']:
            need |= {'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'}
        if self.profile['nav']:
            need |= {'front_left_wheel_joint', 'rear_right_wheel_joint'}
        missing = need - self.joint_names
        res.append(('joint_states content', not missing, f'missing {sorted(missing)}' if missing else 'ok'))

        chains = []
        if self.profile['nav']:
            chains += [('map', 'odom'), ('odom', 'base_link'), ('base_link', 'lidar_link')]
        if self.profile['arm']:
            root = 'base_link' if self.profile['nav'] else 'world'
            chains += [(root, 'arm_base_link'), ('arm_base_link', 'gripper_frame_link')]
        if self.profile['camera']:
            chains += [('base_link', 'camera_optical_link')]
        for a, b in chains:
            try:
                self.tf_buffer.lookup_transform(a, b, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=2.0))
                res.append((f'TF {a} -> {b}', True, 'ok'))
            except Exception as e:  # noqa: BLE001
                res.append((f'TF {a} -> {b}', False, str(e).splitlines()[0][:80]))

        if self.profile['arm']:
            res += self.check_controllers()
            for name in ('/arm_controller/follow_joint_trajectory', '/gripper_controller/follow_joint_trajectory'):
                c = ActionClient(self, FollowJointTrajectory, name)
                res.append((f'action {name}', c.wait_for_server(timeout_sec=5.0), ''))
        if self.profile['nav']:
            c = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            res.append(('action navigate_to_pose', c.wait_for_server(timeout_sec=10.0), ''))

        fails = 0
        for name, ok, info in res:
            fails += not ok
            (log.info if ok else log.error)(f'[{"PASS" if ok else "FAIL"}] {name:55s} {info}')
        log.info(f'==== {len(res) - fails}/{len(res)} checks passed')
        return fails

    def _expected_topics(self):
        t = [('/clock',), ('/joint_states',)]
        if self.profile['nav']:
            t += [('/odom',), ('/scan',), ('/map',)]
        if self.profile['camera']:
            t += [('/camera/image',), ('/camera/depth_image',)]
        return t

    def check_controllers(self):
        try:
            from controller_manager_msgs.srv import ListControllers
        except ImportError:
            return [('controllers', False, 'controller_manager_msgs not installed')]
        cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        if not cli.wait_for_service(timeout_sec=5.0):
            return [('controller_manager service', False, 'not available')]
        fut = cli.call_async(ListControllers.Request())
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(5.0) or fut.result() is None:
            return [('list_controllers', False, 'timeout')]
        states = {c.name: c.state for c in fut.result().controller}
        out = []
        for n in ('joint_state_broadcaster', 'arm_controller', 'gripper_controller'):
            out.append((f'controller {n}', states.get(n) == 'active', states.get(n, 'not loaded')))
        return out


def main(args=None):
    rclpy.init(args=args)
    node = SmokeTest()
    ex, _ = spin_in_background(node)
    try:
        fails = node.run()
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(min(fails, 125))


if __name__ == '__main__':
    main()
