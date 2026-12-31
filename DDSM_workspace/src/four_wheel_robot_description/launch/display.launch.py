"""RViz preview of the robot model (no simulator).

    ros2 launch four_wheel_robot_description display.launch.py                              # base + SO-101
    ros2 launch four_wheel_robot_description display.launch.py model:=four_wheel_robot       # base only
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('four_wheel_robot_description')
    xacro_file = PathJoinSubstitution([share, 'urdf', [LaunchConfiguration('model'), '.urdf.xacro']])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='mobile_manipulator',
                              description='four_wheel_robot | mobile_manipulator'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2'),
    ])
