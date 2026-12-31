"""RGB-D object detector node (Phase G).

Subscribes   /camera/image (rgb8/bgr8/rgba8/bgra8), /camera/depth_image (32FC1 m or 16UC1 mm),
             /camera/camera_info
Publishes    /detected_object             geometry_msgs/PoseStamped (target_frame, default map)
             /detected_object/confidence  std_msgs/Float32 in [0, 1]
             /detected_object/marker      visualization_msgs/Marker
Parameters   target_frame [map], object_size [0.04 x3], hue_ranges [[0,15],[345,360]],
             s_min [0.5], v_min [0.25], min_pixels [30], rate [5.0 Hz], max_stamp_skew [0.15 s]

Only the latest image pair is processed (rate-limited), with the camera
pose looked up in TF at the image timestamp so detections are consistent
while the base moves.
"""
import math
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker

from .geom import transform_to_matrix, yaw_to_quat
from .perception_core import color_mask, localize


def image_to_numpy(msg: Image):
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        ch = 3 if enc in ('rgb8', 'bgr8') else 4
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        img = img[..., :3]
        return img[..., ::-1] if enc.startswith('bgr') else img
    if enc == '32fc1':
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
    if enc in ('16uc1', 'mono16'):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(
            msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000.0
    raise ValueError(f'unsupported encoding {msg.encoding}')


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        d = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.target_frame = d('target_frame', 'map')
        self.size = list(d('object_size', [0.04, 0.04, 0.04]))
        hr = list(d('hue_ranges', [0.0, 15.0, 345.0, 360.0]))
        self.hue_ranges = [(hr[i], hr[i + 1]) for i in range(0, len(hr) - 1, 2)]
        self.s_min = float(d('s_min', 0.5))
        self.v_min = float(d('v_min', 0.25))
        self.min_pixels = int(d('min_pixels', 30))
        self.period = 1.0 / float(d('rate', 5.0))
        self.max_skew = float(d('max_stamp_skew', 0.15))
        self.rgb = self.depth = self.info = None
        self.last = 0.0
        self.create_subscription(Image, '/camera/image', self._rgb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth_image', self._depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._info, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, '/detected_object', 10)
        self.conf_pub = self.create_publisher(Float32, '/detected_object/confidence', 10)
        self.marker_pub = self.create_publisher(Marker, '/detected_object/marker', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(self.period, self.process)

    def _rgb(self, m):
        self.rgb = m

    def _depth(self, m):
        self.depth = m

    def _info(self, m):
        self.info = m

    def process(self):
        if self.rgb is None or self.depth is None or self.info is None:
            return
        t_rgb = Time.from_msg(self.rgb.header.stamp)
        t_d = Time.from_msg(self.depth.header.stamp)
        if abs((t_rgb - t_d).nanoseconds) * 1e-9 > self.max_skew:
            return
        if t_rgb.nanoseconds == self.last:
            return
        self.last = t_rgb.nanoseconds
        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, self.rgb.header.frame_id, t_rgb,
                                                 timeout=Duration(seconds=0.1))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'TF {self.target_frame} <- {self.rgb.header.frame_id}: {e}',
                                      throttle_duration_sec=5.0)
            return
        try:
            rgb = image_to_numpy(self.rgb)
            depth = image_to_numpy(self.depth)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=10.0)
            return
        t0 = time.monotonic()
        det = localize(rgb, depth, list(self.info.k), transform_to_matrix(tf.transform), self.size,
                       self.min_pixels, hue_ranges=self.hue_ranges, s_min=self.s_min, v_min=self.v_min)
        if det is None:
            self.conf_pub.publish(Float32(data=0.0))
            red_pixels = int(color_mask(
                rgb, hue_ranges=self.hue_ranges, s_min=self.s_min, v_min=self.v_min).sum())
            self.get_logger().warning(
                f'no usable red-object pose (red pixels={red_pixels}, '
                f'depth encoding={self.depth.encoding}, image={self.rgb.width}x{self.rgb.height}); '
                'check that the cube is in view and has valid depth',
                throttle_duration_sec=5.0)
            return
        ps = PoseStamped()
        ps.header.frame_id = self.target_frame
        ps.header.stamp = self.rgb.header.stamp
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in det.position)
        _, _, qz, qw = yaw_to_quat(det.yaw)
        ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        # confidence first, so subscribers pair it with this pose
        self.conf_pub.publish(Float32(data=float(det.confidence)))
        self.pose_pub.publish(ps)
        m = Marker()
        m.header = ps.header
        m.ns, m.id, m.type, m.action = 'detected_object', 0, Marker.CUBE, Marker.ADD
        m.pose = ps.pose
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in self.size)
        m.color.r, m.color.g, m.color.a = 1.0, 1.0, 0.6
        self.marker_pub.publish(m)
        self.get_logger().debug(f'detected at {np.round(det.position, 3)} yaw {math.degrees(det.yaw):.0f} '
                                f'conf {det.confidence:.2f} ({(time.monotonic() - t0) * 1000:.0f} ms)')


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
