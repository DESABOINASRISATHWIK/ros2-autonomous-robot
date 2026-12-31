"""Standalone SO-101 in Gazebo + Phase A2 controller smoke test."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('so101_description')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'grasp_object': ''}.items())
    test = Node(package='so101_manipulation', executable='arm_smoke_test', output='screen',
                parameters=[{'use_sim_time': True}])
    return LaunchDescription([DeclareLaunchArgument('gui', default_value='true'), sim, test])
