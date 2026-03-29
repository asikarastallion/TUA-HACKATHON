from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bridge_mappings = [
        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/world/moon/model/rover/link/base_link/sensor/front_laser/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        "/world/moon/model/rover/link/base_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        "/model/rover/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/model/rover/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        "/world/moon/model/rover/link/base_link/sensor/rs_front/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/world/moon/model/rover/link/base_link/sensor/rs_left/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/world/moon/model/rover/link/base_link/sensor/rs_right/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/world/moon/model/rover/link/base_link/sensor/rs_back/image@sensor_msgs/msg/Image[gz.msgs.Image",
    ]

    # Keep Gazebo topic names in bridge arguments and normalize ROS-side names
    # via remapping so downstream stacks can consume canonical ROS topic names.
    bridge_remappings = [
        (
            "/world/moon/model/rover/link/base_link/sensor/front_laser/scan",
            "/scan",
        ),
        (
            "/world/moon/model/rover/link/base_link/sensor/imu_sensor/imu",
            "/imu/data",
        ),
        ("/model/rover/odometry", "/odom"),
        ("/model/rover/tf", "/tf"),
        ("/world/moon/model/rover/link/base_link/sensor/rs_front/image", "/camera/front/image_raw"),
        ("/world/moon/model/rover/link/base_link/sensor/rs_left/image", "/camera/left/image_raw"),
        ("/world/moon/model/rover/link/base_link/sensor/rs_right/image", "/camera/right/image_raw"),
        ("/world/moon/model/rover/link/base_link/sensor/rs_back/image", "/camera/rear/image_raw"),
    ]

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="rover_parameter_bridge",
        output="screen",
        arguments=bridge_mappings,
        remappings=bridge_remappings,
    )

    return LaunchDescription([bridge_node])