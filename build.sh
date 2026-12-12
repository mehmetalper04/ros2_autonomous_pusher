#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

set +u
source /opt/ros/jazzy/setup.bash
set -u

# Remove Python bytecode/cache directories accidentally created in source.
find src -type d -name '__pycache__' -prune -exec rm -rf {} +
find src -type f -name '*.pyc' -delete

rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy --skip-keys=ament_python
colcon build --symlink-install
