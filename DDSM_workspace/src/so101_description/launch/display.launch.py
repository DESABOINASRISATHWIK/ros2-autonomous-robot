"""RViz + joint_state_publisher_gui for the SO-101 (no simulator).

Do NOT run this together with the Gazebo launch: the GUI would publish
fabricated /joint_states that fight the real joint_state_broadcaster.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('so101_description')
    xacro_file = os.path.join(pkg, 'urdf', 'so101_standalone.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, " grasp_object:=''"]), value_type=str)
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             output='screen'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(pkg, 'config', 'so101.rviz')]),
    ])
