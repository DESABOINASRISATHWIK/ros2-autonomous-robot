"""ONE-COMMAND mobile manipulation simulation (Phase E-H).

    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py
    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py object_source:=perception
    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py explore:=true
    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py language_commands:=true
    ros2 launch mobile_manipulator_bringup mobile_manipulator.launch.py mission:=false   # just the robot

Brings up:
  Gazebo (unpaused) + mobile_manipulation.world
  mobile_manipulator model (base + SO-101 + front LiDAR + RGB-D), spawned ONCE
  bridges (clock, cmd_vel, odom, scan, joint states, camera, grasp attach/detach, ground truth)
  odom_tf_broadcaster (single odom->base_footprint publisher)
  controllers: joint_state_broadcaster -> arm_controller + gripper_controller (chained)
  slam_toolbox (lifecycle, auto configure/activate), Nav2
  optional: frontier_explorer, object_detector, mission_coordinator, RViz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent,
                            IncludeLaunchDescription, LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    bringup = get_package_share_directory('mobile_manipulator_bringup')
    gz_pkg = get_package_share_directory('four_wheel_robot_gazebo')
    desc = get_package_share_directory('four_wheel_robot_description')
    so101 = get_package_share_directory('so101_description')
    lc = LaunchConfiguration

    model_name = 'mobile_manipulator'
    xacro_file = os.path.join(desc, 'urdf', 'mobile_manipulator.urdf.xacro')
    controllers_yaml = os.path.join(so101, 'config', 'so101_controllers.yaml')
    nav2_params = os.path.join(bringup, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(bringup, 'config', 'slam_params.yaml')
    mission_params = os.path.join(bringup, 'config', 'mission.yaml')
    detector_params = os.path.join(bringup, 'config', 'detector.yaml')

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(bringup, 'worlds', 'mobile_manipulation.world')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'explore',
            default_value=PythonExpression([
                "'true' if '", lc('language_commands'), "' == 'true' else 'false'"
            ]),
            description='map the environment before the mission (defaults on with language commands)'),
        DeclareLaunchArgument('mission', default_value='true', description='start the mission coordinator'),
        DeclareLaunchArgument('language_commands', default_value='false', choices=['true', 'false'],
                              description='enable local vision-language mission commands'),
        DeclareLaunchArgument('language_model', default_value='qwen3-vl'),
        DeclareLaunchArgument('map_save_path',
                              default_value=os.path.join(os.path.expanduser('~'), '.ros', 'maps', 'explored_map'),
                              description='prefix for saved exploration map files'),
        DeclareLaunchArgument('information_radius', default_value='2.0',
                              description='unknown-space lookahead radius in metres'),
        DeclareLaunchArgument('information_weight', default_value='0.4',
                              description='weight for nearby unknown-space gain'),
        DeclareLaunchArgument('visited_radius', default_value='0.3',
                              description='revisit exclusion radius for reached goals in metres'),
        DeclareLaunchArgument(
            'object_source',
            default_value=PythonExpression([
                "'perception' if '", lc('language_commands'), "' == 'true' else 'known'"
            ]),
                              description='known | ground_truth | perception'),
        DeclareLaunchArgument('odometry_source', default_value='wheel',
                              choices=['wheel', 'ground_truth'],
                              description='wheel encoders or Gazebo base pose for SLAM and Nav2'),
        DeclareLaunchArgument('use_camera', default_value='true', description='enable the mast camera'),
        DeclareLaunchArgument('use_wrist_camera', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    resource_paths = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(so101)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc)),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'world': lc('world'), 'gui': lc('gui')}.items())

    xacro_args = ['controllers_yaml:=', controllers_yaml, ' grasp_object:=pickup_cube',
                  ' use_camera:=', lc('use_camera'),
                  ' use_wrist_camera:=', lc('use_wrist_camera')]
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'spawn_robot.launch.py')),
        launch_arguments={'model': xacro_file, 'xacro_args': xacro_args, 'name': model_name,
                          'x': lc('x'), 'y': lc('y'), 'yaw': lc('yaw')}.items())

    truth_odom_enabled = PythonExpression(["'", lc('odometry_source'), "' == 'ground_truth'"])
    wheel_odom_output = PythonExpression(["'/wheel/odom' if ", truth_odom_enabled, " else '/odom'"])
    base_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'bridge.launch.py')),
        launch_arguments={'model_name': model_name, 'odom_output': wheel_odom_output}.items())

    extra_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='manipulation_bridge',
        output='screen',
        arguments=[
            '/so101/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/so101/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/model/pickup_cube/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ],
        remappings=[('/model/pickup_cube/pose', '/ground_truth/object_pose')],
        parameters=[{'use_sim_time': True}])

    wrist_camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='wrist_camera_bridge',
        output='screen', condition=IfCondition(lc('use_wrist_camera')),
        arguments=[
            '/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/wrist_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        parameters=[{'use_sim_time': True}])

    gazebo_odom = Node(package='mobile_manipulator_bringup', executable='gazebo_odometry',
                       output='screen', condition=IfCondition(truth_odom_enabled),
                       parameters=[{'use_sim_time': True}])
    odom_tf = Node(package='four_wheel_robot_gazebo', executable='odom_tf_broadcaster',
                   output='screen', parameters=[{'use_sim_time': True}])

    # ---- controllers: wait for the spawn process, then chain the spawners
    common = ['--controller-manager', '/controller_manager',
              '--controller-manager-timeout', '120', '--switch-timeout', '30',
              '--param-file', controllers_yaml]
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster'] + common)
    arm_ctrl = Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=['arm_controller', 'gripper_controller'] + common)
    # spawn_robot.launch.py's 'create' node is named spawn_robot; we cannot
    # target it across the include, so start the spawner right away - it waits
    # for /controller_manager (controller-manager-timeout) and the switch is
    # only attempted once the controller manager exists inside Gazebo.
    chain = RegisterEventHandler(OnProcessExit(
        target_action=jsb,
        on_exit=[LogInfo(msg='joint_state_broadcaster active -> spawning arm/gripper controllers'),
                 arm_ctrl]))

    # ---- SLAM toolbox (lifecycle)
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace='', output='screen',
                         parameters=[slam_params, {'use_sim_time': True, 'use_lifecycle_manager': False}])
    slam_configure = EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                                 transition_id=Transition.TRANSITION_CONFIGURE))
    slam_activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                              transition_id=Transition.TRANSITION_ACTIVATE))]))

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'navigation.launch.py')),
        launch_arguments={'params_file': nav2_params}.items())

    explorer = Node(package='frontier_explorer', executable='frontier_explorer_node', output='screen',
                    parameters=[{'use_sim_time': True, 'return_to_start': False,
                                 'map_save_path': lc('map_save_path'),
                                 'information_radius': lc('information_radius'),
                                 'information_weight': lc('information_weight'),
                                 'visited_radius': lc('visited_radius')}],
                    condition=IfCondition(lc('explore')))

    detector = Node(package='mobile_manipulator_bringup', executable='object_detector', output='screen',
                    parameters=[detector_params, {'use_sim_time': True}],
                    condition=IfCondition(lc('use_camera')))

    mission_autostart = ParameterValue(
        PythonExpression(["'", lc('language_commands'), "' == 'false'"]), value_type=bool)
    language = Node(package='mobile_manipulator_bringup', executable='language_mission',
                    output='screen', condition=IfCondition(lc('language_commands')),
                    parameters=[{'model': lc('language_model')}])

    mission = Node(package='mobile_manipulator_bringup', executable='mission_coordinator', output='screen',
                   parameters=[mission_params, {'use_sim_time': True,
                                                'object_source': lc('object_source'),
                                                'explore_first': lc('explore'),
                                                'autostart': mission_autostart}],
                   condition=IfCondition(lc('mission')))

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                arguments=['-d', os.path.join(bringup, 'rviz', 'mobile_manipulator.rviz')],
                parameters=[{'use_sim_time': True}], condition=IfCondition(lc('rviz')))

    return LaunchDescription(args + resource_paths + [
        sim, spawn, base_bridge, extra_bridge, wrist_camera_bridge, gazebo_odom, odom_tf, jsb, chain,
        slam, slam_configure, slam_activate, nav2, explorer, detector, mission, language, rviz])
