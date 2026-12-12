"""Show the SO-101 in RViz: the driver (real arm or mock) feeds robot_state_publisher."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('so101_description')
    drv = get_package_share_directory('so101_driver')
    with open(os.path.join(desc, 'urdf', 'so101.urdf')) as f:
        urdf = f.read()
    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='so101_driver', executable='driver_node', output='screen',
             parameters=[os.path.join(drv, 'config', 'so101.yaml'),
                         {'use_mock': LaunchConfiguration('use_mock')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(desc, 'rviz', 'so101.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
