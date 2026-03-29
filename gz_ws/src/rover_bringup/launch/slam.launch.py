import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share_dir = get_package_share_directory("rover_bringup")
    nav2_prep_launch = os.path.join(bringup_share_dir, "launch", "nav2_prep.launch.py")
    slam_params = os.path.join(bringup_share_dir, "config", "slam_toolbox.yaml")
    rviz_config = os.path.join(bringup_share_dir, "rviz", "slam.rviz")

    include_nav2_prep = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_prep_launch)
    )

    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "bond_timeout": 10.0,
            "node_names": ["slam_toolbox"],
        }],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        additional_env={"LD_PRELOAD": "/usr/lib/x86_64-linux-gnu/libpthread.so.0"},
    )

    return LaunchDescription([
        include_nav2_prep,
        slam_toolbox_node,
        lifecycle_manager,
        rviz_node,
    ])