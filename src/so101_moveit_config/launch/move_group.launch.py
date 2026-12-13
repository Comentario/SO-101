"""MoveIt for the SO-101: the driver (real or mock), robot_state_publisher, move_group, RViz."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    desc = get_package_share_directory('so101_description')
    cfg = get_package_share_directory('so101_moveit_config')
    drv = get_package_share_directory('so101_driver')
    moveit = (MoveItConfigsBuilder('so101', package_name='so101_moveit_config')
              .robot_description(file_path=os.path.join(desc, 'urdf', 'so101.urdf'))
              .robot_description_semantic(file_path='config/so101.srdf')
              .robot_description_kinematics(file_path='config/kinematics.yaml')
              .joint_limits(file_path='config/joint_limits.yaml')
              .trajectory_execution(file_path='config/moveit_controllers.yaml',
                                    moveit_manage_controllers=False)
              .planning_pipelines(pipelines=['ompl'])
              .to_moveit_configs())
    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='false'),
        # mock only: ticks where a block stops the gripper (0 = no block)
        DeclareLaunchArgument('mock_object_ticks', default_value='0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # serial port; after a usbipd re-attach WSL can leave a ghost ttyACM0 and use ttyACM1
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        Node(package='so101_driver', executable='driver_node', output='screen',
             parameters=[os.path.join(drv, 'config', 'so101.yaml'),
                         {'port': LaunchConfiguration('port'),
                          'use_mock': LaunchConfiguration('use_mock'),
                          'mock_object_ticks': ParameterValue(
                              LaunchConfiguration('mock_object_ticks'), value_type=int)}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[moveit.robot_description]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[moveit.to_dict()]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(cfg, 'rviz', 'moveit.rviz')],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines,
                         moveit.joint_limits],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
