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

# Default: the SLAM-frame map (origin = robot start pose). reference_map.yaml uses world coordinates.
MAP="${1:-src/pushbot_bringup/maps/competition_map.yaml}"
if [[ ! -f "$MAP" ]]; then
  echo "HATA: Harita bulunamadı: $MAP" >&2
  echo "Önce ./run_mapping.sh ve ./save_map.sh çalıştırın." >&2
  exit 2
fi

# The saved SLAM map is local to the initial robot pose (map pose approximately 0,0).
# The included reference map is expressed directly in competition-world coordinates.
if [[ "$(basename "$MAP")" == "reference_map.yaml" ]]; then
  DEFAULT_PARAMS="src/pushbot_bringup/config/nav2_params_reference.yaml"
else
  DEFAULT_PARAMS="src/pushbot_bringup/config/nav2_params.yaml"
fi
PARAMS="${NAV2_PARAMS_FILE:-$DEFAULT_PARAMS}"
if [[ ! -f "$PARAMS" ]]; then
  echo "HATA: Nav2 parametre dosyası bulunamadı: $PARAMS" >&2
  exit 2
fi

ros2 launch pushbot_bringup navigation.launch.py map:="$(realpath "$MAP")" params_file:="$(realpath "$PARAMS")"
