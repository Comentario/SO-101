"""block_detector: blue blocks in the overhead image -> TF block_1, block_2 and /blocks."""
import os

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from so101_cameras.blocks import block_pose, find_blobs


def quat_z(yaw):
    return 0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2))


def matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class BlockDetector(Node):
    def __init__(self):
        super().__init__('block_detector')
        ext = os.path.join(get_package_share_directory('so101_cameras'), 'config',
                           'overhead_extrinsics.yaml')
        with open(ext) as f:
            e = yaml.safe_load(f)
        self.declare_parameter('block_size', 0.0255)
        self.declare_parameter('table_xyz', e['table_xyz'])
        self.declare_parameter('table_normal', e['table_normal'])
        # only blocks inside this box of base_link are kept (the arm's blue base is outside it)
        self.declare_parameter('workspace', [0.18, 0.45, -0.25, 0.25])
        self.declare_parameter('area_min', 600)
        self.declare_parameter('area_max', 2000)
        self.K = self.D = None
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseArray, 'blocks', 1)
        self.create_subscription(CameraInfo, '/overhead/camera_info', self.on_info, 1)
        self.create_subscription(CompressedImage, '/overhead/image_raw/compressed',
                                 self.on_image, qos_profile_sensor_data)

    def on_info(self, msg):
        self.K, self.D = np.array(msg.k).reshape(3, 3), np.array(msg.d)

    def on_image(self, msg):
        if self.K is None or not self.K.any():
            self.get_logger().warn('no camera_info (calibration) yet', throttle_duration_sec=5.0)
            return
        try:
            T = matrix(self.tf_buffer.lookup_transform('base_link', msg.header.frame_id,
                                                       rclpy.time.Time()))
        except Exception as err:
            self.get_logger().warn(f'no TF: {err}', throttle_duration_sec=5.0)
            return
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        p = self.get_parameter
        x0, x1, y0, y1 = p('workspace').value
        poses = []
        for blob in find_blobs(image, p('area_min').value, p('area_max').value):
            pose = block_pose(blob, self.K, self.D, T, p('table_xyz').value,
                              p('table_normal').value, p('block_size').value)
            if x0 <= pose[0] <= x1 and y0 <= pose[1] <= y1:
                poses.append(pose)
        # no tracking: two identical blocks are named by distance to the base, nearest first
        poses.sort(key=lambda q: q[0] ** 2 + q[1] ** 2)
        out = PoseArray()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'base_link'
        for i, (x, y, z, yaw) in enumerate(poses[:2], 1):
            t = TransformStamped()
            t.header = out.header
            t.child_frame_id = f'block_{i}'
            tr = t.transform.translation
            tr.x, tr.y, tr.z = x, y, z
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = quat_z(yaw)
            self.broadcaster.sendTransform(t)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = quat_z(yaw)
            out.poses.append(pose)
        self.pub.publish(out)
        if len(poses) != 2:
            self.get_logger().warn(f'found {len(poses)} blocks, expected 2',
                                   throttle_duration_sec=5.0)


def main():
    rclpy.init()
    rclpy.spin(BlockDetector())
