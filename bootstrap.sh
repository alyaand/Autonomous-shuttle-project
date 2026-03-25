#!/usr/bin/env bash

# --- Shell-agnostic Root Detection ---
if [ -n "$BASH_SOURCE" ]; then
    SCRIPT_PATH="$BASH_SOURCE"
elif [ -n "$ZSH_VERSION" ]; then
    SCRIPT_PATH="${(%):-%x}"
else
    SCRIPT_PATH="$0"
fi

REPO_ROOT="$(cd "$(dirname "$SCRIPT_PATH")" && pwd)"

cd "$REPO_ROOT/.."
WS_ROOT="$(pwd)"

echo "Detected Repo Root: $REPO_ROOT"
echo "Detected Workspace Root: $WS_ROOT"

set -e

echo "[1/6] Checking ROS2 Humble..."
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
  echo "ERROR: ROS2 Humble not found at /opt/ros/humble."
  exit 1
fi

echo "[2/6] Installing python deps..."
python3 -m pip install --user --upgrade pip
python3 -m pip install --user python-dotenv "python-socketio[client]"

echo "[3/6] Resolving ROS dependencies via rosdep..."
if [ ! -d "/etc/ros/rosdep/sources.list.d/" ]; then
  sudo rosdep init
fi

rosdep update
rosdep install --from-paths "$REPO_ROOT" --ignore-src -y --rosdistro humble

echo "[4/6] Building workspace at $WS_ROOT..."
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3

echo "[5/6] Env file setup:"
TARGET_ENV="$REPO_ROOT/nift_gnss_beacon/.env"
EXAMPLE_ENV="$REPO_ROOT/nift_gnss_beacon/.env_example"

if [ ! -f "$TARGET_ENV" ]; then
  echo "  .env not found. Creating a fresh .env from template..."
  cp "$EXAMPLE_ENV" "$TARGET_ENV"

  # Prompt for the sensitive key
  echo "  --------------------------------------------------------"
  echo "  ACTION REQUIRED: The NiFT stack requires the Octane Key."
  echo -n "  Please paste the Skyline password (input will be hidden): "
  read -s OCTANE_KEY
  echo "" # Move to a new line after the hidden input

  if [ -z "$OCTANE_KEY" ]; then
    echo "  ⚠️  No key entered. You will need to manually edit $TARGET_ENV later."
  else
    # Use sed to swap the empty line with the key
    # We use '|' as a delimiter in case the password contains '/'
    sed -i "s|^MCITY_OCTANE_KEY=.*|MCITY_OCTANE_KEY=$OCTANE_KEY|" "$TARGET_ENV"
    echo "  ✅ Key successfully injected into .env!"
  fi
  echo "  --------------------------------------------------------"
else
  echo "  .env already exists. Skipping creation to preserve your current settings."
fi

echo "[6/6] Done build."
echo "Next (every new terminal):"
if [[ "$SHELL" == *"zsh"* ]]; then
    echo "  source /opt/ros/humble/setup.zsh"
    echo "  source $WS_ROOT/install/setup.zsh"
else
    echo "  source /opt/ros/humble/setup.bash"
    echo "  source $WS_ROOT/install/setup.bash"
fi