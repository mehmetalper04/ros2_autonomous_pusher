#!/usr/bin/env bash
set -Eeuo pipefail

cd "$(dirname "$0")"

# Aynı anda ikinci simülasyonun başlamasını engelle
LOCK_FILE="/tmp/pushbot_simulation.lock"

exec 9>"$LOCK_FILE"

if ! flock -n 9; then
    echo "HATA: Simülasyon zaten çalışıyor!"
    exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u

echo "Gazebo ve robot başlatılıyor..."

ros2 launch pushbot_bringup simulation.launch.py "$@"
