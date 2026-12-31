"""ROS 2 interface to the simulated SO-101 (used by every manipulation node).

* reads the URDF from /robot_description (transient-local) -> kinematics
* merges /joint_states (wheel and arm joints may arrive in separate msgs)
* sends FollowJointTrajectory goals to arm_controller / gripper_controller
* attach/detach for the Gazebo DetachableJoint virtual grasp
* blocking helpers that are safe to call from a worker thread while a
  MultiThreadedExecutor spins the node.
"""
from __future__ import annotations

import threading
import time
from typing import Dict, List, Optional, Sequence

import numpy as np
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ament_index_python.packages import get_package_share_directory

from .collision import CollisionChecker, JawGeometry
from .kinematics import ARM_JOINTS, KinematicChain
from .trajectory import plan_waypoints

GRIPPER_JOINT = 'gripper'


def _dur(t: float) -> Duration:
    sec = int(t)
    return Duration(sec=sec, nanosec=int((t - sec) * 1e9))


def wait_future(fut, timeout: float) -> bool:
    """Block the calling (worker) thread until an rclpy future is done."""
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    if fut.done():
        return True
    return ev.wait(timeout)


class ArmInterface:
    def __init__(self, node: Node, arm_action: str = '/arm_controller/follow_joint_trajectory',
                 gripper_action: str = '/gripper_controller/follow_joint_trajectory',
                 base_link: str = 'arm_base_link', tip_link: str = 'gripper_frame_link'):
        self.node = node
        self.log = node.get_logger()
        self.cb = ReentrantCallbackGroup()
        self.base_link, self.tip_link = base_link, tip_link

        p = node.declare_parameter
        self.max_vel = float(p('max_joint_velocity', 1.0).value)        # rad/s
        self.max_acc = float(p('max_joint_acceleration', 2.0).value)    # rad/s^2
        self.traj_dt = float(p('trajectory_dt', 0.05).value)
        self.goal_margin = float(p('goal_timeout_margin', 5.0).value)

        self._lock = threading.Lock()
        self._pos: Dict[str, float] = {}
        self._vel: Dict[str, float] = {}
        self._stamp = 0.0
        self.chain: Optional[KinematicChain] = None
        self.checker: Optional[CollisionChecker] = None
        self.jaw_geometry: Optional[JawGeometry] = None
        self._urdf_event = threading.Event()
        self._active_goals: List = []
        self.estop = False
        self.planner_home = None   # optional safe via-point for collision retries

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, '/robot_description', self._on_urdf, latched,
                                 callback_group=self.cb)
        node.create_subscription(JointState, '/joint_states', self._on_js, 50, callback_group=self.cb)
        self.arm_client = ActionClient(node, FollowJointTrajectory, arm_action, callback_group=self.cb)
        self.grip_client = ActionClient(node, FollowJointTrajectory, gripper_action, callback_group=self.cb)
        self.attach_pub = node.create_publisher(Empty, '/so101/attach', 10)
        self.detach_pub = node.create_publisher(Empty, '/so101/detach', 10)

    # ------------------------------------------------------------ inputs
    @staticmethod
    def _resolve_collision_mesh(uri):
        package, _, relative = uri.removeprefix('package://').partition('/')
        return f'{get_package_share_directory(package)}/{relative}'

    def _on_urdf(self, msg: String):
        if self.chain is not None:
            return
        try:
            chain = KinematicChain(msg.data, self.base_link, self.tip_link)
            self.jaw_geometry = JawGeometry(msg.data, chain, self._resolve_collision_mesh)
            self.checker = CollisionChecker(chain)
            self.chain = chain
            self.log.info(f'kinematics ready: {self.chain.joint_names} '
                          f'({self.base_link} -> {self.tip_link})')
            self._urdf_event.set()
        except Exception as e:  # noqa: BLE001
            self.log.error(f'cannot build kinematic chain from URDF: {e}')

    def _on_js(self, msg: JointState):
        with self._lock:
            for i, n in enumerate(msg.name):
                if i < len(msg.position):
                    self._pos[n] = msg.position[i]
                if i < len(msg.velocity):
                    self._vel[n] = msg.velocity[i]
            self._stamp = time.monotonic()

    # ------------------------------------------------------------ state
    def wait_ready(self, timeout: float = 60.0) -> bool:
        t0 = time.monotonic()
        if not self._urdf_event.wait(timeout):
            self.log.error('no /robot_description received')
            return False
        for c, n in ((self.arm_client, 'arm'), (self.grip_client, 'gripper')):
            left = max(1.0, timeout - (time.monotonic() - t0))
            if not c.wait_for_server(timeout_sec=left):
                self.log.error(f'{n} trajectory action server not available - '
                               'are the controllers ACTIVE? (ros2 control list_controllers)')
                return False
        while time.monotonic() - t0 < timeout:
            if self.joint_positions() is not None:
                return True
            time.sleep(0.1)
        self.log.error('no /joint_states for the arm joints - is joint_state_broadcaster active?')
        return False

    def joint_positions(self, names: Sequence[str] = ARM_JOINTS) -> Optional[np.ndarray]:
        with self._lock:
            if not all(n in self._pos for n in names):
                return None
            return np.array([self._pos[n] for n in names])

    def joint_velocities(self, names: Sequence[str] = ARM_JOINTS) -> Optional[np.ndarray]:
        with self._lock:
            if not all(n in self._vel for n in names):
                return None
            return np.array([self._vel[n] for n in names])

    def gripper_position(self) -> Optional[float]:
        v = self.joint_positions([GRIPPER_JOINT])
        return None if v is None else float(v[0])

    def joint_state_age(self) -> float:
        return time.monotonic() - self._stamp

    # ------------------------------------------------------------ motion
    def _send(self, client: ActionClient, traj: JointTrajectory, duration: float):
        if self.estop:
            return False, 'e-stop active'
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        fut = client.send_goal_async(goal)
        if not wait_future(fut, 10.0) or fut.result() is None:
            return False, 'goal send timed out'
        gh = fut.result()
        if not gh.accepted:
            return False, 'goal rejected by controller'
        self._active_goals.append(gh)
        rfut = gh.get_result_async()
        if self.node.get_parameter('use_sim_time').value:
            ok = self._wait_sim_result(rfut, duration + self.goal_margin)
            timeout_reason = 'trajectory deadline or stalled simulation clock'
        else:
            timeout = 3.0 * duration + self.goal_margin
            ok = wait_future(rfut, timeout)
            timeout_reason = f'no result within {timeout:.1f}s'
        self._active_goals.remove(gh)
        if not ok:
            gh.cancel_goal_async()
            return False, f'{timeout_reason} (goal cancelled)'
        res = rfut.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'status {res.status}, error_code {res.result.error_code}: {res.result.error_string}'
        if res.result.error_code != 0:
            return False, f'error_code {res.result.error_code}: {res.result.error_string}'
        return True, 'ok'

    def _wait_sim_result(self, future, timeout):
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        clock = self.node.get_clock()
        last_sim = clock.now().nanoseconds
        end_sim = last_sim + int(timeout * 1e9)
        last_progress = time.monotonic()
        while not ready.wait(0.1):
            now = clock.now().nanoseconds
            if now >= end_sim or now < last_sim:
                return False
            if now > last_sim:
                last_sim = now
                last_progress = time.monotonic()
            elif time.monotonic() - last_progress > 10.0:
                return False
        return True

    def move_joints(self, waypoints: Sequence[Sequence[float]], speed: float = 1.0,
                    check_collisions: bool = True, ignore: Sequence[str] = ()):
        """Move the 5 arm joints through waypoints (current state prepended)."""
        q0 = self.joint_positions()
        if q0 is None:
            return False, 'no joint state'
        wps = [q0] + [np.asarray(w, float) for w in waypoints]
        for w in wps[1:]:
            if not self.chain.within_limits(w, tol=1e-3):
                return False, f'waypoint outside joint limits: {np.round(w, 3)}'
        pts = plan_waypoints(wps, self.max_vel, self.max_acc, self.traj_dt, speed_scale=speed)
        if check_collisions and self.checker is not None and self.checker.boxes:
            rep = self.checker.check_path([p.q for p in pts[::2]], ignore=ignore)
            if not rep.ok:
                return False, 'path in collision: ' + ', '.join(rep.hits[:3])
        traj = JointTrajectory()
        traj.joint_names = list(ARM_JOINTS)
        for p in pts:
            jp = JointTrajectoryPoint()
            jp.positions = [float(v) for v in p.q]
            jp.velocities = [float(v) for v in p.qd]
            jp.accelerations = [float(v) for v in p.qdd]
            jp.time_from_start = _dur(p.t)
            traj.points.append(jp)
        return self._send(self.arm_client, traj, pts[-1].t)

    def move_gripper(self, position: float, duration: float = 1.0):
        lo, hi = -0.174533, 1.74533
        if self.chain is not None and GRIPPER_JOINT in self.chain.all_joints:
            j = self.chain.all_joints[GRIPPER_JOINT]
            lo, hi = j.lower, j.upper
        position = float(np.clip(position, lo, hi))
        traj = JointTrajectory()
        traj.joint_names = [GRIPPER_JOINT]
        jp = JointTrajectoryPoint()
        jp.positions = [position]
        jp.time_from_start = _dur(duration)
        traj.points.append(jp)
        return self._send(self.grip_client, traj, duration)

    def cancel_all(self):
        for gh in list(self._active_goals):
            gh.cancel_goal_async()

    def emergency_stop(self):
        """Cancel motion and hold the current position."""
        self.estop = True
        self.cancel_all()

    def clear_estop(self):
        self.estop = False

    # ------------------------------------------------------------ grasp
    def attach(self):
        self.attach_pub.publish(Empty())

    def detach(self):
        self.detach_pub.publish(Empty())

    def fk(self, q=None) -> np.ndarray:
        q = self.joint_positions() if q is None else q
        return self.chain.fk(q)


def spin_in_background(node: Node):
    """Spin node with a MultiThreadedExecutor in a daemon thread."""
    from rclpy.executors import MultiThreadedExecutor
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    return ex, t
