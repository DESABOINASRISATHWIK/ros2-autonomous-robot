"""Frontier exploration with Nav2 (hardened, Phase D).

Improvements over the first version:
  * vectorised frontier detection + 8-connected clustering; tiny clusters
    (noise) are dropped (min_frontier_size)
  * goal = frontier cell nearest the cluster centroid, moved out of
    high-cost cells of /global_costmap/costmap so the footprint fits
  * score = frontier length - distance_weight * distance (not "farthest")
  * blacklist of failed / rejected / timed-out goals (radius-based)
  * no-progress watchdog: cancels a goal that has not brought the robot
    closer for progress_timeout seconds
  * repeated-goal suppression and a cap on attempts per region
  * termination: after `empty_cycles_to_finish` cycles without a valid
    frontier publishes /exploration_complete (latched Bool) and optionally
    saves the map with slam_toolbox and returns to the start pose.

Parameters (defaults in brackets):
  min_frontier_size [8 cells], min_goal_distance [0.6], max_goal_distance [15.0],
  distance_weight [0.5], information_radius [2.0], information_weight [0.4],
  turn_weight [0.15], blacklist_radius [0.8], visited_radius [0.3], progress_timeout [30.0],
  goal_timeout [180.0], empty_cycles_to_finish [5], return_to_start [true],
  map_save_path [''], robot_frame ['base_link'], global_frame ['map'],
  costmap_topic ['/global_costmap/costmap'], period [2.0]
"""
import math
import time

import numpy as np
import rclpy
import rclpy.time
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

from .frontier_core import find_frontiers, select


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')
        p = self.declare_parameter
        self.min_size = int(p('min_frontier_size', 8).value)
        self.min_dist = float(p('min_goal_distance', 0.6).value)
        self.max_dist = float(p('max_goal_distance', 15.0).value)
        self.dist_w = float(p('distance_weight', 0.5).value)
        self.info_radius = float(p('information_radius', 2.0).value)
        self.info_weight = float(p('information_weight', 0.4).value)
        self.turn_weight = float(p('turn_weight', 0.15).value)
        self.bl_radius = float(p('blacklist_radius', 0.8).value)
        self.visited_radius = float(p('visited_radius', 0.3).value)
        self.progress_timeout = float(p('progress_timeout', 30.0).value)
        self.goal_timeout = float(p('goal_timeout', 180.0).value)
        self.empty_to_finish = int(p('empty_cycles_to_finish', 5).value)
        self.return_to_start = bool(p('return_to_start', True).value)
        self.map_save_path = str(p('map_save_path', '').value)
        self.robot_frame = str(p('robot_frame', 'base_link').value)
        self.global_frame = str(p('global_frame', 'map').value)
        costmap_topic = str(p('costmap_topic', '/global_costmap/costmap').value)
        period = float(p('period', 2.0).value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, latched)
        self.create_subscription(OccupancyGrid, costmap_topic, self.cost_cb, 1)
        self.done_pub = self.create_publisher(Bool, '/exploration_complete', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/frontiers', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.map = None
        self.cost = None
        self.goal_handle = None
        self.goal_xy = None
        self.goal_sent_t = 0.0
        self.best_dist = math.inf
        self.best_dist_t = 0.0
        self.blacklist = []
        self.visited = []
        self.empty_cycles = 0
        self.start_xy = None
        self.finished = False
        self.stats = dict(goals_sent=0, reached=0, failed=0, timeouts=0)
        self.t_start = time.monotonic()
        self.done_pub.publish(Bool(data=False))
        self.create_timer(period, self.explore)
        self.get_logger().info('Frontier explorer started.')

    # ------------------------------------------------------------------ inputs
    def map_cb(self, msg):
        self.map = msg

    def cost_cb(self, msg):
        self.cost = msg

    def robot_xy(self):
        pose = self.robot_pose()
        return None if pose is None else pose[:2]

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, rclpy.time.Time())
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'no {self.global_frame}->{self.robot_frame}: {e}',
                                      throttle_duration_sec=5.0)
            return None

    def _grids(self):
        info = self.map.info
        grid = np.asarray(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        cost = None
        if self.cost is not None:
            ci = self.cost.info
            same = (ci.width == info.width and ci.height == info.height
                    and abs(ci.resolution - info.resolution) < 1e-6
                    and abs(ci.origin.position.x - info.origin.position.x) < 1e-3
                    and abs(ci.origin.position.y - info.origin.position.y) < 1e-3)
            if same:
                cost = np.asarray(self.cost.data, dtype=np.int16).reshape(ci.height, ci.width)
        return grid, cost

    # ------------------------------------------------------------------ loop
    def explore(self):
        if self.finished or self.map is None:
            return
        rpose = self.robot_pose()
        if rpose is None:
            return
        rxy = rpose[:2]
        if self.start_xy is None:
            self.start_xy = rxy
        if self.goal_handle is not None:
            self.watchdog(rxy)
            return

        info = self.map.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y

        def to_world(r, c):
            return ox + (c + 0.5) * res, oy + (r + 0.5) * res

        grid, cost = self._grids()
        frontiers = find_frontiers(grid, cost, min_size=self.min_size)
        pick = select(frontiers, rxy, to_world, res, self.blacklist, self.bl_radius,
                      self.min_dist, self.max_dist, grid=grid,
                      info_radius_m=self.info_radius, info_weight=self.info_weight,
                      visited=self.visited, visited_radius=self.visited_radius,
                      robot_yaw=rpose[2], turn_weight=self.turn_weight,
                      dist_weight=self.dist_w)
        self.publish_markers(frontiers, to_world, pick)
        if pick is None:
            self.empty_cycles += 1
            self.get_logger().info(
                f'{len(frontiers)} frontier clusters, none eligible '
                f'({self.empty_cycles}/{self.empty_to_finish})')
            if self.empty_cycles >= self.empty_to_finish:
                self.finish()
            return
        self.empty_cycles = 0
        f, (gx, gy), s = pick
        self.get_logger().info(f'{len(frontiers)} clusters; goal ({gx:.2f}, {gy:.2f}) '
                               f'size {f.size} cells, score {s:.2f}')
        self.send_goal(gx, gy, rxy)

    def send_goal(self, x, y, rxy):
        if not self.nav.server_is_ready():
            self.get_logger().warning('waiting for navigate_to_pose server', throttle_duration_sec=5.0)
            return
        yaw = math.atan2(y - rxy[1], x - rxy[0])
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.global_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.goal_xy = (x, y)
        self.goal_sent_t = self.best_dist_t = time.monotonic()
        self.best_dist = math.hypot(x - rxy[0], y - rxy[1])
        self.goal_handle = 'pending'
        self.stats['goals_sent'] += 1
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, fut):
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().warning('goal rejected -> blacklisted')
            self.fail_current()
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        status = fut.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.stats['reached'] += 1
            self.visited.append(self.goal_xy)
            self.get_logger().info('frontier reached')
            self.goal_handle = None
        elif status == GoalStatus.STATUS_CANCELED and self.goal_handle == 'cancelled':
            self.goal_handle = None
        else:
            self.get_logger().warning(f'navigation ended with status {status} -> blacklisted')
            self.fail_current()

    def fail_current(self):
        if self.goal_xy is not None:
            self.blacklist.append(self.goal_xy)
        self.stats['failed'] += 1
        self.goal_handle = None

    def watchdog(self, rxy):
        if self.goal_xy is None or not hasattr(self.goal_handle, 'cancel_goal_async'):
            return
        now = time.monotonic()
        d = math.hypot(self.goal_xy[0] - rxy[0], self.goal_xy[1] - rxy[1])
        if d < self.best_dist - 0.2:
            self.best_dist, self.best_dist_t = d, now
        if now - self.best_dist_t > self.progress_timeout or now - self.goal_sent_t > self.goal_timeout:
            self.get_logger().warning(f'no progress toward ({self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f}) '
                                      '-> cancel + blacklist')
            self.stats['timeouts'] += 1
            gh = self.goal_handle
            self.blacklist.append(self.goal_xy)
            self.goal_handle = 'cancelled'
            gh.cancel_goal_async()

    # ------------------------------------------------------------------ end
    def finish(self):
        self.finished = True
        dt = time.monotonic() - self.t_start
        grid, _ = self._grids()
        known = float(np.mean(grid >= 0)) * 100
        self.get_logger().info(f'EXPLORATION COMPLETE in {dt:.0f}s: {self.stats}, '
                               f'{known:.1f}% of map grid known')
        self.done_pub.publish(Bool(data=True))
        if self.map_save_path:
            self.save_map()
        if self.return_to_start and self.start_xy is not None:
            rxy = self.robot_xy() or self.start_xy
            self.goal_handle = None
            self.send_goal(self.start_xy[0], self.start_xy[1], rxy)

    def save_map(self):
        try:
            from slam_toolbox.srv import SaveMap
            from std_msgs.msg import String
        except ImportError:
            self.get_logger().warning('slam_toolbox not importable; map not saved')
            return
        cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        if not cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warning('/slam_toolbox/save_map not available')
            return
        req = SaveMap.Request()
        req.name = String(data=self.map_save_path)
        cli.call_async(req)
        self.get_logger().info(f'requested map save to {self.map_save_path}(.pgm/.yaml)')

    def publish_markers(self, frontiers, to_world, pick):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = self.global_frame
        m.ns, m.id, m.type, m.action = 'frontiers', 0, Marker.POINTS, Marker.ADD
        m.scale.x = m.scale.y = 0.05
        m.color.r, m.color.g, m.color.a = 1.0, 0.5, 1.0
        from geometry_msgs.msg import Point
        for f in frontiers:
            for r, c in f.cells[::2]:
                x, y = to_world(r, c)
                m.points.append(Point(x=x, y=y, z=0.05))
        ma.markers.append(m)
        if pick is not None:
            g = Marker()
            g.header.frame_id = self.global_frame
            g.ns, g.id, g.type, g.action = 'goal', 1, Marker.SPHERE, Marker.ADD
            g.pose.position.x, g.pose.position.y = pick[1]
            g.pose.orientation.w = 1.0
            g.scale.x = g.scale.y = g.scale.z = 0.25
            g.color.g, g.color.a = 1.0, 1.0
            ma.markers.append(g)
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
