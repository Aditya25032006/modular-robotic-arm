"""Simulation-only RGB-D color detector for the two known package types."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped


def image_array(msg, channels, dtype):
    item = np.dtype(dtype).itemsize
    row = msg.step // item
    data = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, row)
    return data[:, :msg.width * channels].reshape(msg.height, msg.width, channels)


def project_pixel(u, v, depth, width, height, fov=1.05):
    """Top-down camera at (0.20, 0, 1.0), looking down world -Z."""
    focal = width / (2 * math.tan(fov / 2))
    return np.array([0.20 - (v - (height - 1) / 2) * depth / focal,
                     -(u - (width - 1) / 2) * depth / focal,
                     1.0 - depth])


class Detector(Node):
    def __init__(self):
        super().__init__('package_detector')
        self.depth = None
        self.depth_stamp = None
        self.create_subscription(Image, '/overhead/depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, '/overhead/image', self.on_rgb, qos_profile_sensor_data)
        self.pose_publishers = {kind: self.create_publisher(PoseStamped, '/detections/' + kind, 10)
                           for kind in ('block', 'cylinder')}

    def on_depth(self, msg):
        if msg.encoding not in ('32FC1', '16UC1'):
            return
        dtype = ('>' if msg.is_bigendian else '<') + ('f4' if msg.encoding == '32FC1' else 'u2')
        self.depth = image_array(msg, 1, dtype)[:, :, 0].astype(float)
        if msg.encoding == '16UC1':
            self.depth *= 0.001
        self.depth_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_rgb(self, msg):
        if self.depth is None or msg.encoding not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(stamp - self.depth_stamp) > 0.25 or self.depth.shape != (msg.height, msg.width):
            return
        channels = 4 if 'a8' in msg.encoding else 3
        rgb = image_array(msg, channels, 'u1')[:, :, :3].astype(float)
        if msg.encoding.startswith('bgr'):
            rgb = rgb[:, :, ::-1]
        red, green, blue = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
        masks = {'block': (red > 90) & (green > 90) & (blue > 90) & (abs(self.depth - .915) < .004),
                 'cylinder': (blue > 80) & (blue > 1.5 * red) & (blue > 1.3 * green)}
        focal = msg.width / (2 * math.tan(1.05 / 2))
        rows, cols = np.ogrid[:msg.height, :msg.width]
        world_x = 0.20 - (rows - (msg.height - 1) / 2) * self.depth / focal
        world_y = -(cols - (msg.width - 1) / 2) * self.depth / focal
        pick_region = (world_x > 0.14) & (world_x < 0.26) & (world_y > -0.14) & (world_y < -0.06)
        for kind, mask in masks.items():
            valid = mask & pick_region & np.isfinite(self.depth) & (self.depth > 0.05) & (self.depth < 1.5)
            ys, xs = np.where(valid)
            if len(xs) < 40:
                continue
            depth = float(np.percentile(self.depth[ys, xs], 20))
            # Use the nearest visible surface to reduce side-face bias.
            top = self.depth[ys, xs] <= depth + 0.008
            if np.count_nonzero(top) < 20:
                continue
            u, v = float((xs[top].min()+xs[top].max())/2), float((ys[top].min()+ys[top].max())/2)
            point = project_pixel(u, v, depth, msg.width, msg.height)
            if not (0.16 < point[0] < 0.25 and -0.135 < point[1] < -0.065):
                continue
            height = 0.02 if kind == 'block' else 0.15
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = 'world'
            out.pose.position.x, out.pose.position.y = float(point[0]), float(point[1])
            out.pose.position.z = float(point[2] - height / 2)
            out.pose.orientation.w = 1.0
            self.pose_publishers[kind].publish(out)


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
