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
MAP="${1:-}"
if [[ -z "$MAP" ]]; then
  MAP="$(ros2 pkg prefix pushbot_bringup)/share/pushbot_bringup/maps/reference_map.yaml"
fi
ros2 launch pushbot_bringup navigation.launch.py map:="$MAP"
