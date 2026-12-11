#!/usr/bin/env bash

# ==============================================================================
# Calibrazione automatica estrinseca camera (Eye-in-Hand) NATIVA (SENZA DOCKER)
# Uso:
#   ./calibrate_camera_native.sh                # Modalità guidata (Freedrive + [INVIO])
#   ./calibrate_camera_native.sh --auto         # Modalità automatica con MoveIt 2
#   ./calibrate_camera_native.sh --sim --auto   # Test in simulazione Gazebo nativa
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_VERSION="${ROS_DISTRO:-jazzy}"

if [ ! -d "/opt/ros/$ROS_VERSION" ]; then
    if [ -d "/opt/ros/humble" ]; then
        ROS_VERSION="humble"
    fi
fi

source "/opt/ros/${ROS_VERSION}/setup.bash"
if [ -f "$PROJECT_DIR/install_native/setup.bash" ]; then
    source "$PROJECT_DIR/install_native/setup.bash"
elif [ -f "$PROJECT_DIR/install/setup.bash" ]; then
    source "$PROJECT_DIR/install/setup.bash"
fi

python3 "$PROJECT_DIR/src/robot_arms/scripts/tools/calibrate_camera_handeye.py" "$@"
