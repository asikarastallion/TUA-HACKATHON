import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def _matching_processes(patterns):
    matches = []
    for pattern in patterns:
        result = subprocess.run(
            ["pgrep", "-fa", pattern],
            capture_output=True,
            text=True,
            check=False,
        )
        if result.returncode != 0:
            continue
        for line in result.stdout.strip().splitlines():
            if not line:
                continue
            if "ros2 launch rover_bringup full_autonomy.launch.py" in line:
                continue
            matches.append(line)
    return matches


def _single_session_guard(_context, *_args, **_kwargs):
    guard_groups = {
        "Gazebo": [r"gz sim"],
        "RViz": [r"rviz2"],
        "SLAM": [r"async_slam_toolbox_node", r"slam_toolbox"],
        "Nav2": [r"planner_server", r"controller_server", r"bt_navigator"],
        "MissionManager": [r"continuous_nav2_manager.py"],
    }

    active = {}
    for label, patterns in guard_groups.items():
        hits = _matching_processes(patterns)
        if hits:
            active[label] = hits

    if active:
        lines = ["Refusing duplicate autonomy stack launch. Existing processes detected:"]
        for label, hits in active.items():
            lines.append(f"- {label}:")
            lines.extend([f"    {h}" for h in hits])
        raise RuntimeError("\n".join(lines))

    return []


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("rover_bringup")
    workspace_root = os.environ.get("ROS_WORKSPACE", "/home/asikarastallion/gz_ws")
    ardupilot_gazebo_share = os.path.join(workspace_root, "src", "ardupilot_gazebo")

    nav2_launch = os.path.join(bringup_share, "launch", "nav2.launch.py")
    default_world = os.path.join(ardupilot_gazebo_share, "worlds", "moon.sdf")
    models_dir = os.path.join(ardupilot_gazebo_share, "models")
    worlds_dir = os.path.join(ardupilot_gazebo_share, "worlds")

    declare_world = DeclareLaunchArgument(
        "world",
        default_value=default_world,
        description="Full path to Gazebo world file",
    )

    declare_use_gui = DeclareLaunchArgument(
        "use_gui",
        default_value="true" if os.environ.get("DISPLAY") else "false",
        description="Run Gazebo with GUI when display is available",
    )

    set_gz_resources = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            models_dir,
            ":",
            worlds_dir,
            ":",
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )

    gz_sim_with_gui = ExecuteProcess(
        cmd=[
            "env",
            "-u",
            "GTK_PATH",
            "-u",
            "LD_PRELOAD",
            "gz",
            "sim",
            "-r",
            LaunchConfiguration("world"),
        ],
        condition=IfCondition(LaunchConfiguration("use_gui")),
        output="screen",
    )

    gz_sim_headless = ExecuteProcess(
        cmd=[
            "env",
            "-u",
            "GTK_PATH",
            "-u",
            "LD_PRELOAD",
            "gz",
            "sim",
            "-s",
            "-r",
            LaunchConfiguration("world"),
        ],
        condition=UnlessCondition(LaunchConfiguration("use_gui")),
        output="screen",
    )

    include_nav2_slam_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch)
    )

    continuous_manager = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(bringup_share, "launch", "continuous_nav2_manager.py"),
        ],
        output="screen",
    )

    graceful_shutdown = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(bringup_share, "launch", "graceful_shutdown_helper.py"),
        ],
        output="screen",
    )

    delayed_nav2_slam_stack = TimerAction(period=2.0, actions=[include_nav2_slam_stack])
    delayed_continuous_manager = TimerAction(period=8.0, actions=[continuous_manager])
    on_shutdown = RegisterEventHandler(OnShutdown(on_shutdown=[graceful_shutdown]))

    return LaunchDescription([
        declare_world,
        declare_use_gui,
        OpaqueFunction(function=_single_session_guard),
        set_gz_resources,
        gz_sim_with_gui,
        gz_sim_headless,
        delayed_nav2_slam_stack,
        delayed_continuous_manager,
        on_shutdown,
    ])
