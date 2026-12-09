
#!/usr/bin/env bash
set -Eeuo pipefail

cd "$(dirname "$0")"

LOCK_FILE="/tmp/pushbot_exploration.lock"
exec 9>"$LOCK_FILE"

if ! flock -n 9; then
    echo "HATA: Keşif oturumu zaten çalışıyor!"
    exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u

MAP_PREFIX="src/pushbot_bringup/maps/competition_map"
mkdir -p "$(dirname "$MAP_PREFIX")"

SIM_PID=""
MAPPING_PID=""
EXPLORER_PID=""

cleanup() {
    echo "Alt süreçler kapatılıyor..."

    for pid in "$EXPLORER_PID" "$MAPPING_PID" "$SIM_PID"; do
        if [[ -n "$pid" ]]; then
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done

    for pid in "$EXPLORER_PID" "$MAPPING_PID" "$SIM_PID"; do
        if [[ -n "$pid" ]]; then
            wait "$pid" 2>/dev/null || true
        fi
    done
}

trap cleanup EXIT INT TERM

echo "[1/6] Gazebo başlatılıyor..."
./run_simulation.sh &
SIM_PID=$!

sleep 12

echo "[2/6] SLAM başlatılıyor..."
./run_mapping.sh &
MAPPING_PID=$!

echo "[3/6] SLAM düğümü bekleniyor..."

deadline=$((SECONDS + 30))

until ros2 lifecycle get /slam_toolbox >/dev/null 2>&1; do
    if (( SECONDS >= deadline )); then
        echo "HATA: SLAM düğümü başlamadı."
        exit 2
    fi
    sleep 1
done

state=$(ros2 lifecycle get /slam_toolbox)

if [[ "$state" == *"unconfigured"* ]]; then
    ros2 lifecycle set /slam_toolbox configure
    state=$(ros2 lifecycle get /slam_toolbox)
fi

if [[ "$state" == *"inactive"* ]]; then
    ros2 lifecycle set /slam_toolbox activate
fi

echo "SLAM etkin."

echo "[4/6] Otonom keşif başlatılıyor..."
ros2 run pushbot_autonomy coverage_explorer &
EXPLORER_PID=$!

echo "/map bekleniyor..."

deadline=$((SECONDS + 90))

until ros2 topic list 2>/dev/null | grep -qx '/map'; do
    if (( SECONDS >= deadline )); then
        echo "HATA: /map yayınlanmadı."
        exit 2
    fi
    sleep 2
done

echo "Harita yayında. Keşif 90 saniye sürecek..."
sleep 90

echo "[5/6] Keşif sürücüsü durduruluyor..."
kill -TERM "$EXPLORER_PID" 2>/dev/null || true
wait "$EXPLORER_PID" 2>/dev/null || true
EXPLORER_PID=""

ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" \
    >/dev/null 2>&1 || true

echo "[6/6] Harita kaydediliyor..."

ros2 run nav2_map_server map_saver_cli \
    -f "$MAP_PREFIX" \
    --ros-args -p use_sim_time:=true

echo "Harita kaydedildi:"
echo "${MAP_PREFIX}.yaml"
echo "${MAP_PREFIX}.pgm"

