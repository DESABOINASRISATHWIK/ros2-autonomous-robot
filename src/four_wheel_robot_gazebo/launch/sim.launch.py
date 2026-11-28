"""Gazebo Sim with a world file, started UNPAUSED (-r)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    pkg = get_package_share_directory('four_wheel_robot_gazebo')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    gz_args = PythonExpression(["'-r -v 2 ' + ('' if '", gui, "' == 'true' else '-s ') + '", world, "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'slam.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        gazebo])
