"""robot_state_publisher + spawn of ONE robot model from a xacro file.

    model       : xacro file (default: base-only four_wheel_robot.urdf.xacro)
    xacro_args  : extra 'name:=value' arguments for xacro
    name, x, y, z, yaw : spawn pose in the world
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory('four_wheel_robot_description')
    default_model = os.path.join(desc, 'urdf', 'four_wheel_robot.urdf.xacro')
    lc = LaunchConfiguration

    robot_description = ParameterValue(
        Command(['xacro ', lc('model'), ' ', lc('xacro_args')]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', name='spawn_robot', output='screen',
        arguments=['-name', lc('name'), '-topic', 'robot_description',
                   '-x', lc('x'), '-y', lc('y'), '-z', lc('z'), '-Y', lc('yaw')])

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=default_model),
        DeclareLaunchArgument('xacro_args', default_value=''),
        DeclareLaunchArgument('name', default_value='four_wheel_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.01',
                              description='Spawn height of the ground-level base_footprint frame'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        # package:// meshes (SO-101) -> model:// lookup through <install>/share
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc)),
        rsp, spawn])
