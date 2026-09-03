from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share = get_package_share_directory(
        'four_wheel_robot_gazebo'
    )

    nav2_params = os.path.join(
        pkg_share,
        'config',
        'nav2_params.yaml'
    )

    # ------------------------------------------------
    # PLANNER SERVER
    # ------------------------------------------------

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[
            nav2_params,
            {
                'use_sim_time': True
            }
        ]
    )

    # ------------------------------------------------
    # CONTROLLER SERVER
    # ------------------------------------------------

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[
            nav2_params,
            {
                'use_sim_time': True
            }
        ]
    )

    # ------------------------------------------------
    # BT NAVIGATOR
    # ------------------------------------------------

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            nav2_params,
            {
                'use_sim_time': True
            }
        ]
    )

    # ------------------------------------------------
    # LIFECYCLE MANAGER
    # ------------------------------------------------

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,

                'autostart': True,

                'node_names': [
                    'planner_server',
                    'controller_server',
                    'bt_navigator'
                ]
            }
        ]
    )

    return LaunchDescription([

        planner_server,

        controller_server,

        bt_navigator,

        lifecycle_manager

    ])
