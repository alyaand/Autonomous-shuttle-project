#!/usr/bin/env bash

# --- Shell-agnostic Root Detection ---
if [ -n "$BASH_SOURCE" ]; then
    SCRIPT_PATH="$BASH_SOURCE"
elif [ -n "$ZSH_VERSION" ]; then
    SCRIPT_PATH="${(%):-%x}"
else
    SCRIPT_PATH="$0"
fi

# 1. Get the directory where THIS script is located (your repo root)
REPO_ROOT="$(cd "$(dirname "$SCRIPT_PATH")" && pwd)"

# 2. Go to the Parent Directory (the actual ros_ws)
cd "$REPO_ROOT/.."
WS_ROOT="$(pwd)"

echo "Detected Repo Root: $REPO_ROOT"
echo "Detected Workspace Root: $WS_ROOT"

set -e

echo "[1/5] Checking ROS2 Humble..."
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
  echo "ERROR: ROS2 Humble not found at /opt/ros/humble."
  exit 1
fi

echo "[2/5] Installing python deps..."
python3 -m pip install --user --upgrade pip
python3 -m pip install --user python-dotenv "python-socketio[client]"

echo "[3/5] Building workspace at $WS_ROOT..."
source /opt/ros/humble/setup.bash

# Run colcon from the workspace root (one level above src)
colcon build --symlink-install --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3

echo "[4/5] Done build."
echo "Next (every new terminal):"
# This detects if YOU are using zsh or bash and gives you the right copy-paste
if [[ "$SHELL" == *"zsh"* ]]; then
    echo "  source /opt/ros/humble/setup.zsh"
    echo "  source $WS_ROOT/install/setup.zsh"
else
    echo "  source /opt/ros/humble/setup.bash"
    echo "  source $WS_ROOT/install/setup.bash"
fi

echo "[5/5] Env file setup:"
TARGET_ENV="$REPO_ROOT/nift_gnss_beacon/.env"

if [ ! -f "$TARGET_ENV" ]; then
  echo "  .env.example not found. Creating a fresh .env for you..."
  cat <<EOF > "$TARGET_ENV"
MCITY_OCTANE_KEY=
MCITY_OCTANE_SERVER=https://octane.um.city
MCITY_OCTANE_NAMESPACE=/octane
MCITY_BEACON_ID=
EOF
  echo "  Created $TARGET_ENV. Please open it and add your MCITY_OCTANE_KEY."
else
  echo "  .env already exists, skipping."
fi