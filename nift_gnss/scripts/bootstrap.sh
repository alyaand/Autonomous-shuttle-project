#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "[1/5] Checking ROS2 Humble..."
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
  echo "ERROR: ROS2 Humble not found at /opt/ros/humble."
  echo "Install ROS2 Humble (Ubuntu 22.04) then rerun."
  exit 1
fi

echo "[2/5] Installing python deps (user-site)..."
python3 -m pip install --user --upgrade pip
python3 -m pip install --user python-dotenv "python-socketio[client]"

echo "[3/5] Building workspace..."
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install

echo "[4/5] Done build."
echo "Next (every new terminal):"
echo "  source /opt/ros/humble/setup.bash"
echo "  source $ROOT/ros2_ws/install/setup.bash"

echo "[5/5] Env file:"
echo "  cp $ROOT/ros2_ws/src/nift_gnss_beacon/.env.example $ROOT/ros2_ws/src/nift_gnss_beacon/.env"
echo "  then edit .env to set MCITY_OCTANE_KEY"
