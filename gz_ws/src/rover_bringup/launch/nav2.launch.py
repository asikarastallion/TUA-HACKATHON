import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share_dir = get_package_share_directory("rover_bringup")
    nav2_bringup_share_dir = get_package_share_directory("nav2_bringup")

    nav2_prep_launch = os.path.join(bringup_share_dir, "launch", "nav2_prep.launch.py")
    slam_params = os.path.join(bringup_share_dir, "config", "slam_toolbox.yaml")
    nav2_params = os.path.join(bringup_share_dir, "config", "nav2_params.yaml")
    nav_rviz = os.path.join(bringup_share_dir, "rviz", "nav2.rviz")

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

    lifecycle_manager_slam = Node(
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

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
    )

    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="true" if os.environ.get("DISPLAY") else "false",
    )

    include_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": "true",
            "params_file": nav2_params,
            "use_collision_monitor": "true",
        }.items(),
    )

    delayed_navigation = TimerAction(
        period=8.0,
        actions=[include_navigation],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_navigation",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
        arguments=["-d", nav_rviz],
        parameters=[{"use_sim_time": True}],
        additional_env={"LD_PRELOAD": "/usr/lib/x86_64-linux-gnu/libpthread.so.0"},
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_rviz,
        include_nav2_prep,
        slam_toolbox_node,
        lifecycle_manager_slam,
        delayed_navigation,
        rviz_node,
    ])