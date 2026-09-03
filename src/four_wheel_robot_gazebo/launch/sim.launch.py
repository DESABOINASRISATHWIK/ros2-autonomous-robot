from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    gazebo_pkg = get_package_share_directory(
        'ros_gz_sim'
    )

    robot_gazebo_pkg = get_package_share_directory(
        'four_wheel_robot_gazebo'
    )

    world_file = os.path.join(
        robot_gazebo_pkg,
        'worlds',
        'slam.world'
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}'
        }.items()
    )

    return LaunchDescription([
        gazebo_launch
    ])
