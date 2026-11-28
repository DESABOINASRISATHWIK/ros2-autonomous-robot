"""Standalone SO-101 in Gazebo + known-pose pick-and-place demo.

    ros2 launch so101_manipulation pick_place_demo.launch.py trials:=6
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = get_package_share_directory('so101_description')
    params = os.path.join(get_package_share_directory('so101_manipulation'), 'config',
                          'pick_place_demo.yaml')
    trials = LaunchConfiguration('trials')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'gazebo.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items())
    # The node itself waits for /robot_description, both action servers and
    # /joint_states, so no timer is needed.
    demo = Node(package='so101_manipulation', executable='pick_place_demo', output='screen',
                parameters=[params, {'trials': trials}])
    return LaunchDescription([
        DeclareLaunchArgument('trials', default_value='4'),
        DeclareLaunchArgument('gui', default_value='true'),
        sim, demo])
