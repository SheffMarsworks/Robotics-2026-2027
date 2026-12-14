#!/bin/bash
# Set up and build the arm workspace in one go: download the third party drivers listed in
# arm.repos, skip the ODrive packages we don't use, install missing dependencies, then build.
#
# Expects the repo to be cloned at <workspace>/src/Robotics-2026-2027, e.g.
#   mkdir -p ~/robot_arm_ws/src && cd ~/robot_arm_ws/src
#   git clone https://github.com/SheffMarsworks/Robotics-2026-2027.git
#   ./Robotics-2026-2027/setup_workspace.sh
#
# Options:
#   --no-rosdep   don't run rosdep (no sudo, nothing installed)
#   --no-build    stop after downloading and setting up, don't run colcon
# Safe to run again: it re-checks the pinned versions and rebuilds.
set -e

ROSDEP=true
BUILD=true
for arg in "$@"; do
    case "$arg" in
        --no-rosdep) ROSDEP=false ;;
        --no-build)  BUILD=false ;;
        *) echo "Unknown option: $arg"; exit 1 ;;
    esac
done

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$(dirname "$REPO")"
WS="$(dirname "$SRC")"
if [ "$(basename "$SRC")" != "src" ]; then
    echo "[setup] The repo should be inside a workspace's src folder, e.g. ~/robot_arm_ws/src/$(basename "$REPO")"
    echo "[setup] It's at $REPO, so stopping."
    exit 1
fi
echo "[setup] workspace: $WS"

ROS_SETUP=/opt/ros/humble/setup.bash
[ -f "$ROS_SETUP" ] || { echo "[setup] $ROS_SETUP not found. Is ROS 2 Humble installed?"; exit 1; }
source "$ROS_SETUP"

command -v vcs >/dev/null || { echo "[setup] vcstool missing: sudo apt install python3-vcstool"; exit 1; }

# 1. Third party drivers at the pinned versions
echo "[setup] downloading third party code from arm.repos"
vcs import "$SRC" < "$REPO/arm.repos"

# 2. Parts of ros_odrive we don't build (these files aren't in git, so make them every time)
touch "$SRC/third_party/ros_odrive/odrive_node/COLCON_IGNORE"
touch "$SRC/third_party/ros_odrive/odrive_botwheel_explorer/COLCON_IGNORE"
echo "[setup] COLCON_IGNORE in ros_odrive/odrive_node and ros_odrive/odrive_botwheel_explorer"

# 3. System dependencies
if [ "$ROSDEP" = true ]; then
    echo "[setup] installing missing dependencies with rosdep (may ask for the sudo password)"
    rosdep install --from-paths "$REPO/arm" "$SRC/third_party" --ignore-src -r -y
fi

# 4. Build the arm only (the drive code isn't built)
if [ "$BUILD" = true ]; then
    cd "$WS"
    colcon build --symlink-install --packages-up-to mars_arm_bringup mars_arm_homing
    echo
    echo "[setup] done. In each new terminal:"
    echo "  cd $WS && source install/setup.bash"
else
    echo "[setup] done, not built. To build:"
    echo "  cd $WS && colcon build --symlink-install --packages-up-to mars_arm_bringup mars_arm_homing"
fi
