from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            # GZ -> ROS only ('[' direction): without this, use_sim_time
            # nodes (slam_toolbox, robot_state_publisher,
            # odom_tf_broadcaster) never receive a clock tick and their
            # notion of "now" stays frozen at 0, which breaks every TF
            # lookup slam_toolbox tries to do.
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        output='screen'
    )

    return LaunchDescription([
        bridge
    ])
