"""Wrist and overhead cameras: /wrist/image_raw and /overhead/image_raw."""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from so101_cameras.devices import find_devices


def camera(name, device):
    cfg = get_package_share_directory('so101_cameras')
    calib = os.path.join(cfg, 'config', name + '_calibration.yaml')
    return Node(
        package='usb_cam', executable='usb_cam_node_exe', name=name, namespace=name,
        output='screen',
        parameters=[{
            'video_device': device,
            'pixel_format': 'mjpeg2rgb',
            'image_width': 1280,
            'image_height': 720,
            'framerate': LaunchConfiguration('fps'),
            'frame_id': name + '_camera',
            'camera_name': name,
            # without a calibration file usb_cam warns and publishes an empty camera_info
            'camera_info_url': 'file://' + calib if os.path.exists(calib) else '',
        }])


def overhead_tf():
    cfg = get_package_share_directory('so101_cameras')
    with open(os.path.join(cfg, 'config', 'overhead_extrinsics.yaml')) as f:
        e = yaml.safe_load(f)
    return Node(package='tf2_ros', executable='static_transform_publisher',
                arguments=[*map(str, e['xyz']), *map(str, e['quat_xyzw']),
                           e['parent'], e['child']])


def detector():
    # numpy 2 in ~/.local breaks the system cv2: keep user site-packages out of this node
    return Node(package='so101_cameras', executable='block_detector', output='screen',
                additional_env={'PYTHONNOUSERSITE': '1'})


def generate_launch_description():
    wrist, overhead = find_devices()
    return LaunchDescription([
        DeclareLaunchArgument('fps', default_value='15.0'),
        DeclareLaunchArgument('detect', default_value='true'),
        overhead_tf(),
        camera('overhead', overhead),
        # started together, the wrist camera dropped off USB/IP and usb_cam aborted
        TimerAction(period=3.0, actions=[camera('wrist', wrist)]),
        GroupAction([detector()], condition=IfCondition(LaunchConfiguration('detect'))),
    ])
