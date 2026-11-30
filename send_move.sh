#!/usr/bin/env bash

# ==============================================================================
# Script per inviare mosse UCI al braccio UR5e (Docker o --native / auto-detect)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$PROJECT_DIR/_common.sh"

MODE_ARG=""
if [ "${1:-}" = "--native" ] || [ "${1:-}" = "--docker" ]; then
    MODE_ARG="$1"
    shift
fi

detect_mode "$MODE_ARG"
load_speed_scale

if [ "$MODE" = "docker" ]; then
    if [ $# -eq 0 ]; then
        docker exec $DOCKER_FLAGS -e ROBOT_SPEED_SCALE="$ROBOT_SPEED_SCALE" "$CONTAINER_NAME" bash -c \
            "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run robot_arms moveit_uci_mover.py"
    elif [ "$1" = "rotate" ]; then
        DEG="${2:-25}"
        docker exec $DOCKER_FLAGS -e ROBOT_SPEED_SCALE="$ROBOT_SPEED_SCALE" "$CONTAINER_NAME" bash -c \
            "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run robot_arms rotate_chessboard.py \"$DEG\""
    else
        docker exec $DOCKER_FLAGS -e ROBOT_SPEED_SCALE="$ROBOT_SPEED_SCALE" "$CONTAINER_NAME" bash -c \
            "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run robot_arms moveit_uci_mover.py \"$*\""
    fi
else
    source_ros_env
    if [ $# -eq 0 ]; then
        ros2 run robot_arms moveit_uci_mover.py
    elif [ "$1" = "rotate" ]; then
        DEG="${2:-25}"
        ros2 run robot_arms rotate_chessboard.py "$DEG"
    else
        ros2 run robot_arms moveit_uci_mover.py "$*"
    fi
fi
