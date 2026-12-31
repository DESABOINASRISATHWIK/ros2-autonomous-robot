"""Mobile BASE only (Phase D): Gazebo + base + bridge + odom TF + SLAM + Nav2.

    ros2 launch four_wheel_robot_gazebo robot_sim.launch.py explore:=true

For the robot WITH the arm use:
    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py
"""
from launch_ros.actions import Node, LifecycleNode
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    EmitEvent,
    LogInfo,
    RegisterEventHandler,
    DeclareLaunchArgument,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.events import matches_action
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    gazebo_pkg = get_package_share_directory(
        'four_wheel_robot_gazebo'
    )

    slam_params_file = os.path.join(
        gazebo_pkg,
        'config',
        'slam_params.yaml'
    )

    # -------------------------
    # Start Gazebo world
    # -------------------------

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'sim.launch.py'
            )
        )
    )

    # -------------------------
    # Spawn robot
    # -------------------------

    spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'spawn_robot.launch.py'
            )
        )
    )

    # -------------------------
    # Start ROS-Gazebo bridge
    # -------------------------

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'bridge.launch.py'
            )
        )
    )
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_pkg,
                'launch',
                'navigation.launch.py'
            )
        )
    )
    # -------------------------
    # Publish odom->base_footprint TF
    # -------------------------

    odom_tf_broadcaster = Node(
        package='four_wheel_robot_gazebo',
        executable='odom_tf_broadcaster',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

    # -------------------------
    # Start SLAM Toolbox
    # -------------------------
    # async_slam_toolbox_node is a LIFECYCLE node: launching it as a plain
    # Node starts the process but leaves it stuck in the "unconfigured"
    # state forever - it will never subscribe properly or publish /map
    # until something sends it through configure -> activate. A regular
    # `ros2 run` from a terminal works because slam_toolbox's own main()
    # only auto-activates when NOT managed by an external lifecycle
    # manager and NOT launched via LifecycleNode with manual transitions
    # pending; inside a launch file we must drive the transitions
    # ourselves, exactly like slam_toolbox's own online_async_launch.py.

    slam_toolbox_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            slam_params_file,
            {
                'use_sim_time': True,
                'use_lifecycle_manager': False
            }
        ]
    )

    # Drive it: unconfigured -> inactive (configure)
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_toolbox_node),
            transition_id=Transition.TRANSITION_CONFIGURE
        )
    )

    # Once it reaches "inactive", drive it: inactive -> active (activate)
    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_toolbox_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[robot_sim.launch.py] slam_toolbox configured, activating...'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_toolbox_node),
                    transition_id=Transition.TRANSITION_ACTIVATE
                ))
            ]
        )
    )
    # -------------------------
    # Frontier exploration (optional)
    # -------------------------
    explorer = Node(
        package='frontier_explorer',
        executable='frontier_explorer_node',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'information_radius': LaunchConfiguration('information_radius'),
                     'information_weight': LaunchConfiguration('information_weight'),
                     'visited_radius': LaunchConfiguration('visited_radius')}],
        condition=IfCondition(LaunchConfiguration('explore'))
    )

    return LaunchDescription([
        DeclareLaunchArgument('explore', default_value='false'),
        DeclareLaunchArgument('information_radius', default_value='2.0'),
        DeclareLaunchArgument('information_weight', default_value='0.4'),
        DeclareLaunchArgument('visited_radius', default_value='0.3'),
        sim_launch,
        spawn_launch,
        bridge_launch,
        odom_tf_broadcaster,
        slam_toolbox_node,
        configure_event,
        activate_event,
        navigation_launch,
        explorer,
    ])
