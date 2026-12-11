#!/usr/bin/env bash

# ==============================================================================
# Script per arrestare la simulazione Gazebo e il container
# ==============================================================================

echo "🛑 Arresto dei container ChessUr5e..."

STOPPED=false
for CONTAINER_NAME in chess_ur5e_sim chess_ur5e_real; do
    if docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
        docker stop "$CONTAINER_NAME" > /dev/null
        echo "✅ Container '${CONTAINER_NAME}' arrestato."
        STOPPED=true
    fi
done

if [ "$STOPPED" = false ]; then
    echo "ℹ️  Nessun container ChessUr5e è attualmente in esecuzione."
fi
