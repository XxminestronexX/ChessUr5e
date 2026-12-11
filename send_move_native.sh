#!/usr/bin/env bash

# ==============================================================================
# Script per inviare mosse ed interagire con Stockfish NATIVAMENTE (SENZA DOCKER)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_VERSION="${ROS_DISTRO:-jazzy}"

if [ ! -d "/opt/ros/$ROS_VERSION" ]; then
    if [ -d "/opt/ros/humble" ]; then
        ROS_VERSION="humble"
    fi
fi

if [ -z "$ROBOT_SPEED_SCALE" ] && [ -f "$PROJECT_DIR/.sim_speed_scale" ]; then
    export ROBOT_SPEED_SCALE="$(cat "$PROJECT_DIR/.sim_speed_scale")"
fi

source "/opt/ros/${ROS_VERSION}/setup.bash"
if [ -f "$PROJECT_DIR/install_native/setup.bash" ]; then
    source "$PROJECT_DIR/install_native/setup.bash"
elif [ -f "$PROJECT_DIR/install/setup.bash" ]; then
    source "$PROJECT_DIR/install/setup.bash"
fi
export PYTHONPATH="$PROJECT_DIR:$PROJECT_DIR/simulation:$PROJECT_DIR/src/robot_arms/scripts/control:$PROJECT_DIR/src/robot_arms/scripts/tools:$PYTHONPATH"

if [ $# -eq 0 ]; then
    # Partita interattiva Umano vs Stockfish con pulsante
    python3 "$PROJECT_DIR/src/robot_arms/scripts/control/moveit_uci_mover.py"
elif [ "$1" == "rotate" ]; then
    # Comando rapido rotazione: ./send_move_native.sh rotate 25
    DEG="${2:-25}"
    python3 "$PROJECT_DIR/src/robot_arms/scripts/tools/rotate_chessboard.py" "$DEG"
else
    # Esecuzione mosse passate da riga di comando o flag (--real-robot)
    python3 "$PROJECT_DIR/src/robot_arms/scripts/control/moveit_uci_mover.py" "$@"
fi
