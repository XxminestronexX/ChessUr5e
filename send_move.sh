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

DOCKER_FLAGS="-i"
if [ -t 0 ]; then
    DOCKER_FLAGS="-it"
fi

if [ $# -eq 0 ]; then
    # Nessun parametro -> Console interattiva
    docker exec $DOCKER_FLAGS -e ROBOT_SPEED_SCALE="${ROBOT_SPEED_SCALE:-1.0}" chess_ur5e_sim bash -c "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 moveit_uci_mover.py"
else
    # Esegue la sequenza di mosse in ordine
    docker exec $DOCKER_FLAGS -e ROBOT_SPEED_SCALE="${ROBOT_SPEED_SCALE:-1.0}" chess_ur5e_sim bash -c "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 moveit_uci_mover.py \"$*\""
fi
