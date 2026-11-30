#!/usr/bin/env bash

# ==============================================================================
# Script per ruotare la scacchiera in Gazebo (Docker o Nativo)
#
# Uso:
#   ./rotate_chessboard.sh 25     # Ruota la scacchiera di +25 gradi
#   ./rotate_chessboard.sh -30    # Ruota la scacchiera di -30 gradi
#   ./rotate_chessboard.sh        # Prompt interattivo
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

if [ "$MODE" = "docker" ]; then
    docker exec $DOCKER_FLAGS "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run robot_arms rotate_chessboard.py ${1:-}"
else
    source_ros_env
    ros2 run robot_arms rotate_chessboard.py "${1:-}"
fi
