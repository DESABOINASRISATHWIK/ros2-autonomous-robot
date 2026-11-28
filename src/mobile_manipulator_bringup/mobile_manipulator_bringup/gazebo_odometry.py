"""Publish planar simulation odometry from Gazebo's stamped model pose."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time

from .geom import pose_to_matrix, wrap, yaw_of, yaw_to_quat


class GazeboOdometry(Node):
    def __init__(self):
        super().__init__('gazebo_odometry')
        self.origin = None
        self.previous = None
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.subscription = self.create_subscription(
            PoseStamped, '/ground_truth/robot_pose', self.publish_odometry, 10)

    def publish_odometry(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        x, y = message.pose.position.x, message.pose.position.y
        yaw = yaw_of(pose_to_matrix(message.pose))
        if self.previous is not None and stamp < self.previous[0]:
            self.origin = self.previous = None

        if self.origin is None:
            self.origin = x, y, yaw
        ox, oy, heading = self.origin
        c, s = math.cos(heading), math.sin(heading)

        odom = Odometry()
        odom.header.stamp = message.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = c * (x - ox) + s * (y - oy)
        odom.pose.pose.position.y = -s * (x - ox) + c * (y - oy)
        _, _, odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = yaw_to_quat(yaw - heading)
        if self.previous is not None:
            previous_stamp, px, py, pyaw = self.previous
            dt = (stamp - previous_stamp) * 1e-9
            if dt == 0.0:
                return
            vx, vy = (x - px) / dt, (y - py) / dt
            c, s = math.cos(yaw), math.sin(yaw)
            odom.twist.twist.linear.x = c * vx + s * vy
            odom.twist.twist.linear.y = -s * vx + c * vy
            odom.twist.twist.angular.z = wrap(yaw - pyaw) / dt
        self.previous = stamp, x, y, yaw
        self.publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
