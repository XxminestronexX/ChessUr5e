#!/usr/bin/env bash

# ==============================================================================
# Script per arrestare la simulazione Gazebo (Docker o Nativo)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$PROJECT_DIR/_common.sh"

detect_mode "${1:-}"

echo "🛑 Arresto della simulazione..."

if [ "$MODE" = "docker" ]; then
    docker stop "$CONTAINER_NAME" > /dev/null
    echo "✅ Container Docker '$CONTAINER_NAME' arrestato con successo."
else
    STOPPED=false
    for pattern in "ur5e_moveit_gazebo.launch.py" "gz sim" "move_group" \
                   "camera_board_recognition_node.py" "stockfish_node.py" \
                   "parameter_bridge" "robot_state_publisher" "rqt_image_view"; do
        if pkill -f "$pattern" > /dev/null 2>&1; then
            STOPPED=true
        fi
    done
    if [ "$STOPPED" = true ]; then
        echo "✅ Processi nativi della simulazione arrestati."
    else
        echo "ℹ️  La simulazione non è attualmente in esecuzione."
    fi
fi
