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
OUT="${1:-src/pushbot_bringup/maps/competition_map}"
mkdir -p "$(dirname "$OUT")"
ros2 run nav2_map_server map_saver_cli -f "$OUT" --ros-args -p use_sim_time:=true
echo "Harita kaydedildi: ${OUT}.yaml ve ${OUT}.pgm"
