#!/usr/bin/env bash
# Fully automatic SLAM mapping run (manual teleop is also allowed before the timed task):
# Gazebo -> SLAM Toolbox -> frontier explorer -> map_saver. Result: competition_map.{yaml,pgm}
set -Eeuo pipefail
cd "$(dirname "$0")"

LOCK_FILE="/tmp/pushbot_exploration.lock"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
  echo "HATA: Keşif oturumu zaten çalışıyor!" >&2
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u

MAP_PREFIX="${1:-src/pushbot_bringup/maps/competition_map}"
mkdir -p "$(dirname "$MAP_PREFIX")" logs

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  echo "Alt süreçler kapatılıyor..."
  for pid in "${PIDS[@]:-}"; do
    [[ -n "$pid" ]] && kill -TERM -- "-$pid" 2>/dev/null || true
  done
  sleep 2
  for pid in "${PIDS[@]:-}"; do
    [[ -n "$pid" ]] && kill -KILL -- "-$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "[1/5] Gazebo + robot başlatılıyor..."
setsid ros2 launch pushbot_bringup simulation.launch.py >logs/mapping_simulation.log 2>&1 9>&- &
PIDS+=("$!")

echo "[2/5] LiDAR ve odometri bekleniyor..."
ready=0
for _ in $(seq 1 90); do
  if timeout 4s ros2 topic echo /scan --once --qos-reliability best_effort >/dev/null 2>&1 \
     && timeout 4s ros2 topic echo /odom --once >/dev/null 2>&1; then ready=1; break; fi
  sleep 1
done
[[ "$ready" -eq 1 ]] || { echo "HATA: /scan veya /odom yok (logs/mapping_simulation.log)" >&2; exit 2; }

echo "[3/5] SLAM Toolbox başlatılıyor..."
setsid ros2 launch pushbot_bringup mapping.launch.py >logs/mapping_slam.log 2>&1 9>&- &
PIDS+=("$!")
for _ in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -qx '/map' && break
  sleep 1
done
ros2 topic list 2>/dev/null | grep -qx '/map' || { echo "HATA: /map yayınlanmadı." >&2; exit 3; }

echo "[4/5] Otonom keşif (frontier) çalışıyor; en fazla 300 sn..."
setsid ros2 run pushbot_autonomy coverage_explorer >logs/mapping_explorer.log 2>&1 9>&- &
EXPLORER=$!
PIDS+=("$EXPLORER")
for _ in $(seq 1 300); do
  kill -0 "$EXPLORER" 2>/dev/null || break
  sleep 1
done
kill -TERM -- "-$EXPLORER" 2>/dev/null || true
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1 || true
sleep 3   # SLAM Toolbox'ın son haritayı yayınlaması için

echo "[5/5] Harita kaydediliyor..."
ros2 run nav2_map_server map_saver_cli -f "$MAP_PREFIX" --ros-args -p use_sim_time:=true
echo "Harita kaydedildi: ${MAP_PREFIX}.yaml / ${MAP_PREFIX}.pgm"
