#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# ROS setup scripts may reference unset optional variables; disable nounset while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
set -u
set +u
source install/setup.bash
set -u
ros2 run pushbot_autonomy task_manager --ros-args -p use_sim_time:=true
