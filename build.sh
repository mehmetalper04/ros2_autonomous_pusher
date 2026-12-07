#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# ROS setup scripts may reference unset optional variables; disable nounset while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
set -u
# ament_python is provided by ROS 2; skip it as an OS rosdep key.
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy --skip-keys=ament_python
colcon build --symlink-install
