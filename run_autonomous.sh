#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")"

# Prevent two copies of the complete mission from spawning duplicate robots.
LOCK_FILE="/tmp/pushbot_simulation.lock"
exec 8>"$LOCK_FILE"
if ! flock -n 8; then
  echo "ERROR: run_autonomous.sh is already running; refusing to spawn a second robot." >&2
  exit 1
fi

# One-command software simulation + localization + Nav2 + cube-pushing mission.
# No physical robot drivers are started. Gazebo communicates only through ROS-GZ.
set +u
source /opt/ros/jazzy/setup.bash
set -u
set +u
source install/setup.bash
set -u

MAP="${1:-src/pushbot_bringup/maps/competition_map.yaml}"
if [[ ! -f "$MAP" ]]; then
  echo "ERROR: Map not found: $MAP" >&2
  exit 2
fi
if [[ "$(basename "$MAP")" == "reference_map.yaml" ]]; then
  PARAMS="${2:-src/pushbot_bringup/config/nav2_params_reference.yaml}"
else
  PARAMS="${2:-src/pushbot_bringup/config/nav2_params.yaml}"
fi
if [[ ! -f "$PARAMS" ]]; then
  echo "ERROR: Nav2 parameter file not found: $PARAMS" >&2
  exit 2
fi

mkdir -p logs
SIM_PID=""
NAV_PID=""
TASK_PID=""
CLEANING=0
stop_group() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  # Launches are started with setsid, so their ROS/Gazebo descendants share
  # one process group and are stopped together (not just the ros2 parent).
  kill -TERM -- "-$pid" 2>/dev/null || true
}
cleanup() {
  [[ "$CLEANING" -eq 0 ]] || return 0
  CLEANING=1
  trap - EXIT INT TERM
  echo
  echo "Stopping mission, Nav2 and Gazebo process groups..."
  stop_group "$TASK_PID"
  stop_group "$NAV_PID"
  stop_group "$SIM_PID"
  for pid in "$TASK_PID" "$NAV_PID" "$SIM_PID"; do
    [[ -n "$pid" ]] || continue
    for _ in $(seq 1 30); do
      kill -0 -- "-$pid" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  echo "All processes started by this run have been stopped."
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "[1/4] Starting Gazebo Harmonic + virtual pusher robot..."
setsid ros2 launch pushbot_bringup simulation.launch.py \
  >logs/simulation.log 2>&1 8>&- &
SIM_PID=$!

echo "[2/4] Waiting for LiDAR and odometry..."
SCAN_READY=0
for _ in $(seq 1 90); do
  if timeout 4s ros2 topic echo /scan --once --qos-reliability best_effort \
      >/dev/null 2>&1; then
    SCAN_READY=1
    break
  fi
  sleep 1
done
if [[ "$SCAN_READY" -ne 1 ]]; then
  echo "ERROR: /scan did not become available. See logs/simulation.log" >&2
  exit 3
fi
for _ in $(seq 1 30); do
  if timeout 3s ros2 topic echo /odom --once >/dev/null 2>&1; then
    break
  fi
  sleep 1
done

echo "[3/4] Starting AMCL + Nav2 (map: $MAP)..."
setsid ros2 launch pushbot_bringup navigation.launch.py \
  map:="$(realpath "$MAP")" params_file:="$(realpath "$PARAMS")" \
  >logs/navigation.log 2>&1 8>&- &
NAV_PID=$!

echo "Waiting for Nav2 action server and AMCL localization..."
NAV_READY=0
AMCL_READY=0
for _ in $(seq 1 120); do
  if ros2 action list 2>/dev/null | grep -q '^/navigate_to_pose$'; then
    NAV_READY=1
  fi
  if [[ "$AMCL_READY" -eq 0 ]] && timeout 3s ros2 topic echo /amcl_pose --once \
      >/dev/null 2>&1; then
    AMCL_READY=1
  fi
  if [[ "$NAV_READY" -eq 1 && "$AMCL_READY" -eq 1 ]]; then
    break
  fi
  sleep 1
done
if [[ "$NAV_READY" -ne 1 ]]; then
  echo "ERROR: Nav2 action server did not start. See logs/navigation.log" >&2
  exit 4
fi
if [[ "$AMCL_READY" -ne 1 ]]; then
  echo "ERROR: AMCL did not publish a pose. Check map, LiDAR and TF; see logs/navigation.log" >&2
  exit 5
fi

echo "[4/4] Starting autonomous cube mission: green -> red -> blue."
echo "Gazebo window stays open. Press Ctrl+C here to stop everything."
setsid ros2 run pushbot_autonomy task_manager --ros-args -p use_sim_time:=true 8>&- &
TASK_PID=$!
wait "$TASK_PID" || TASK_STATUS=$?
TASK_STATUS="${TASK_STATUS:-0}"
exit "$TASK_STATUS"
