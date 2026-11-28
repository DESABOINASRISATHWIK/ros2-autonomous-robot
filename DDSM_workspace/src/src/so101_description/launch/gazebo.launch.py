"""Standalone SO-101 in Gazebo Sim — one command, reproducible.

    ros2 launch so101_description gazebo.launch.py
    ros2 launch so101_description gazebo.launch.py gui:=false rviz:=true

Start-up order (each step waits for the previous one to EXIT successfully,
instead of guessing with timers):

    gz sim (unpaused, -r) + robot_state_publisher + /clock bridge
      -> spawn 'so101' exactly once
         -> spawner joint_state_broadcaster
            -> spawner arm_controller gripper_controller

Nothing here hard-codes a home directory: the URDF is produced by xacro,
the controller YAML path is resolved with get_package_share_directory and
GZ_SIM_RESOURCE_PATH is extended so package:// meshes resolve.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler,
                            LogInfo)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('so101_description')
    xacro_file = os.path.join(pkg, 'urdf', 'so101_standalone.urdf.xacro')
    controllers_yaml = os.path.join(pkg, 'config', 'so101_controllers.yaml')
    default_world = os.path.join(pkg, 'worlds', 'so101_pick_place.sdf')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    grasp_object = LaunchConfiguration('grasp_object')
    mount_z = LaunchConfiguration('mount_z')

    args = [
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('grasp_object', default_value='test_cube',
                              description="gz model the virtual grasp may attach ('' disables)"),
        DeclareLaunchArgument('mount_z', default_value='0.40'),
    ]

    # package://so101_description/... -> <install>/share/so101_description/...
    resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg))

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file,
                 ' controllers_yaml:=', controllers_yaml,
                 ' grasp_object:=', grasp_object,
                 ' mount_z:=', mount_z]),
        value_type=str)

    # -r  : start UNPAUSED. A paused world never calls the gz_ros2_control
    #       update loop, which makes every controller switch time out.
    gz_args = PythonExpression([
        "'-r -v 3 ' + ('' if '", gui, "' == 'true' else '-s ') + '", world, "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='so101_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/so101/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/so101/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/model/test_cube/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ],
        parameters=[{'use_sim_time': True}])

    spawn = Node(
        package='ros_gz_sim', executable='create', name='spawn_so101', output='screen',
        arguments=['-name', 'so101', '-topic', 'robot_description',
                   '-x', '0', '-y', '0', '-z', '0'])

    common = ['--controller-manager', '/controller_manager',
              '--controller-manager-timeout', '60',
              '--switch-timeout', '30']
    jsb_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster'] + common)
    arm_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['arm_controller', 'gripper_controller'] + common)

    after_spawn = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[LogInfo(msg='so101 spawned -> starting joint_state_broadcaster'), jsb_spawner]))
    after_jsb = RegisterEventHandler(OnProcessExit(
        target_action=jsb_spawner,
        on_exit=[LogInfo(msg='joint_state_broadcaster up -> starting arm/gripper controllers'),
                 arm_spawner]))

    rviz_node = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'config', 'so101.rviz')],
        parameters=[{'use_sim_time': True}], condition=IfCondition(rviz))

    return LaunchDescription(args + [
        resource_path, gazebo, rsp, bridge, spawn, after_spawn, after_jsb, rviz_node])
