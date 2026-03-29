#!/usr/bin/env bash
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH COLCON_CURRENT_PREFIX ROS_PACKAGE_PATH PYTHONPATH
source /opt/ros/jazzy/setup.bash
source /home/asikarastallion/gz_ws/install/setup.bash
python3 /home/asikarastallion/gz_ws/test_runs/speed_diagnose.py
