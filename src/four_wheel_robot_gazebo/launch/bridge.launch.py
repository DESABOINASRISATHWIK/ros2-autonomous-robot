"""ROS <-> Gazebo bridge for the mobile base.

Directions: '@' bidirectional, '[' gz->ROS, ']' ROS->gz.
gz /model/<name>/tf is intentionally NOT bridged (odom_tf_broadcaster is the
single publisher of odom->base_footprint; two publishers cause TF_OLD_DATA /
jumping transforms).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    model = LaunchConfiguration('model_name')
    odom_output = LaunchConfiguration('odom_output')
    # PosePublisher on the robot inserted via ros_gz_sim create publishes
    # under the factory entity's name. DiffDrive keeps its /model/.../tf topic.
    gt_topic = PythonExpression(["'/' + '", model, "' + '/pose'"])
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='base_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            [gt_topic, '@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'],
        ],
        remappings=[(gt_topic, '/ground_truth/robot_pose'), ('/odom', odom_output)],
        parameters=[{'use_sim_time': True}])
    return LaunchDescription([
        DeclareLaunchArgument('model_name', default_value='four_wheel_robot'),
        DeclareLaunchArgument('odom_output', default_value='/odom'),
        bridge])
