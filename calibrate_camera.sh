#!/usr/bin/env bash

# ==============================================================================
# Wrapper per calibrazione automatica estrinseca camera (Eye-in-Hand)
# Uso:
#   ./calibrate_camera.sh                # Modalità guidata (Freedrive + [INVIO])
#   ./calibrate_camera.sh --auto         # Modalità automatica con MoveIt 2
#   ./calibrate_camera.sh --sim --auto   # Test in simulazione Gazebo
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

DOCKER_FLAGS="-i"
if [ -t 0 ]; then
    DOCKER_FLAGS="-it"
fi

TARGET_CONTAINER=""
if docker ps --format '{{.Names}}' | grep -q "^chess_ur5e_real$"; then
    TARGET_CONTAINER="chess_ur5e_real"
elif docker ps --format '{{.Names}}' | grep -q "^chess_ur5e_sim$"; then
    TARGET_CONTAINER="chess_ur5e_sim"
fi

if [ -n "$TARGET_CONTAINER" ]; then
    docker exec $DOCKER_FLAGS "$TARGET_CONTAINER" bash -c \
        "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 src/robot_arms/scripts/tools/calibrate_camera_handeye.py $*"
else
    ROS_VERSION="${ROS_DISTRO:-jazzy}"
    source "/opt/ros/${ROS_VERSION}/setup.bash"
    if [ -f "$PROJECT_DIR/install_native/setup.bash" ]; then
        source "$PROJECT_DIR/install_native/setup.bash"
    elif [ -f "$PROJECT_DIR/install/setup.bash" ]; then
        source "$PROJECT_DIR/install/setup.bash"
    fi
    python3 "$PROJECT_DIR/src/robot_arms/scripts/tools/calibrate_camera_handeye.py" "$@"
fi
