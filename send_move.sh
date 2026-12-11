#!/usr/bin/env bash

# Script per inviare mosse UCI al braccio UR5e
# Supporta:
#  1) Modalità interattiva (nessun argomento):
#       ./send_move.sh
#  2) Mossa singola:
#       ./send_move.sh e2e4
#  3) Stringa di mosse (tra virgolette o separate da spazi o numeri di mossa):
#       ./send_move.sh "e2e4 e7e5 g1f3"
#       ./send_move.sh e2e4 e7e5 g1f3
#       ./send_move.sh "1. e2e4 e7e5 2. g1f3"

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -z "$ROBOT_SPEED_SCALE" ] && [ -f "$PROJECT_DIR/.sim_speed_scale" ]; then
    ROBOT_SPEED_SCALE="$(cat "$PROJECT_DIR/.sim_speed_scale")"
fi

CONTAINER_NAME="chess_ur5e_sim"
if docker ps --format '{{.Names}}' | grep -q "^chess_ur5e_real$"; then
    CONTAINER_NAME="chess_ur5e_real"
elif echo " $* " | grep -qE " --real(-robot)? "; then
    if docker ps --format '{{.Names}}' | grep -q "^chess_ur5e_real$"; then
        CONTAINER_NAME="chess_ur5e_real"
    fi
fi

DOCKER_FLAGS="-i"
if [ -t 0 ]; then
    DOCKER_FLAGS="-it"
fi

ENV_FLAGS=(-e "ROBOT_SPEED_SCALE=${ROBOT_SPEED_SCALE:-1.0}")
if [ -n "$GRIPPER_SQUEEZE_MM" ]; then
    ENV_FLAGS+=(-e "GRIPPER_SQUEEZE_MM=${GRIPPER_SQUEEZE_MM}")
fi
if [ -n "$REAL_ROBOT" ]; then
    ENV_FLAGS+=(-e "REAL_ROBOT=${REAL_ROBOT}")
fi

if [ $# -eq 0 ]; then
    # Nessun parametro -> Console interattiva
    docker exec $DOCKER_FLAGS "${ENV_FLAGS[@]}" "$CONTAINER_NAME" bash -c "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 src/robot_arms/scripts/control/moveit_uci_mover.py"
else
    # Esegue la sequenza di mosse o flag (--real-robot)
    docker exec $DOCKER_FLAGS "${ENV_FLAGS[@]}" "$CONTAINER_NAME" bash -c "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 src/robot_arms/scripts/control/moveit_uci_mover.py $*"
fi
