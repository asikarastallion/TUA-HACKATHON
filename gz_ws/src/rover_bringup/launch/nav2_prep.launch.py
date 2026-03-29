import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share_dir = get_package_share_directory("rover_bringup")
    bridge_launch = os.path.join(bringup_share_dir, "launch", "gz_bridge.launch.py")
    ekf_config = os.path.join(bringup_share_dir, "config", "ekf.yaml")

    include_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bridge_launch)
    )

    # Canonical sensor frames for Nav2 ecosystem consumers.
    static_lidar = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_lidar_link",
        arguments=["0", "0", "0", "0", "0", "0", "rover/base_link", "lidar_link"],
        parameters=[{"use_sim_time": True}],
    )

    static_imu = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_imu_link",
        arguments=["0", "0", "0", "0", "0", "0", "rover/base_link", "imu_link"],
        parameters=[{"use_sim_time": True}],
    )

    static_laser_alias = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_laser_alias",
        arguments=["0", "0", "0", "0", "0", "0", "lidar_link", "rover/base_link/front_laser"],
        parameters=[{"use_sim_time": True}],
    )

    static_imu_alias = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_imu_alias",
        arguments=["0", "0", "0", "0", "0", "0", "imu_link", "rover/base_link/imu_sensor"],
        parameters=[{"use_sim_time": True}],
    )

    # Bridge Nav2/SLAM's expected odom frame into Gazebo's native rover/odom tree.
    static_odom_rover = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_odom_rover",
        arguments=["0", "0", "0", "0", "0", "0", "odom", "rover/odom"],
        parameters=[{"use_sim_time": True}],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config],
    )

    return LaunchDescription([
        include_bridge,
        static_lidar,
        static_imu,
        static_laser_alias,
        static_imu_alias,
        static_odom_rover,
        ekf_node,
    ])