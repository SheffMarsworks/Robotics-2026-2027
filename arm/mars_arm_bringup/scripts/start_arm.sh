#!/bin/bash
# Start the arm. Extra arguments go to arm.launch.py, e.g.
#   ./start_arm.sh use_mock_odrive:=true use_mock_cubemars:=true   # simulated motors, CAN left alone
#   ./start_arm.sh                                                  # motors as hardware.yaml says
#   ./start_arm.sh mock_joints:=elbow_joint,wrist_p_joint           # force joints to sim (no spaces)
# Unless both mock arguments are given, can0 is brought up at 1 Mbit/s first and taken down on exit.
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# The workspace is the first folder above this script that has install/setup.bash
WS="$SCRIPT_DIR"
while [ "$WS" != "/" ] && [ ! -f "$WS/install/setup.bash" ]; do WS="$(dirname "$WS")"; done
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "[mars] no install/setup.bash above $SCRIPT_DIR, build the workspace first"; exit 1
fi

SIM=false
if [[ " $* " == *" use_mock_odrive:=true "* && " $* " == *" use_mock_cubemars:=true "* ]]; then
    SIM=true
fi

if [ "$SIM" = false ]; then
    cleanup() { echo "[mars] bringing can0 down"; sudo ip link set can0 down 2>/dev/null || true; }
    trap cleanup EXIT
    "$SCRIPT_DIR/setup_can.sh" can0 1000000
else
    echo "[mars] simulated motors, not touching CAN"
fi

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
echo "[mars] workspace: $WS"
ros2 launch mars_arm_bringup arm.launch.py "$@"
