#!/usr/bin/env bash
set -e

# ==============================================================================
# Script di avvio automatico della simulazione Gazebo Sim + MoveIt 2 (Chess UR5e)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER_NAME="chess_ur5e_sim"
IMAGE_NAME="ros2-jazzy-gazebo"

ELO=2000
SPEED=1.0
FORCE_BUILD=false

while getopts "d:v:bh" opt; do
    case "$opt" in
        d) ELO="$OPTARG" ;;
        v) SPEED="$OPTARG" ;;
        b) FORCE_BUILD=true ;;
        h)
            echo "Uso: $0 [-d <elo>] [-v <velocita>] [-b]"
            echo "  -d <elo>       Punteggio Elo Stockfish (default: 2000, range Stockfish: 1320-3190)"
            echo "  -v <velocita>  Percentuale velocità robot da 0.1 a 1.0 (default: 1.0)"
            echo "  -b             Forza rebuild colcon dentro il container Docker"
            exit 0
            ;;
        *)
            echo "Uso: $0 [-d <elo>] [-v <velocita>] [-b]" >&2
            exit 1
            ;;
    esac
done

if ! [[ "$ELO" =~ ^[0-9]+$ ]]; then
    echo "⚠️ Valore -d (Elo) non valido: '$ELO'. Deve essere un intero (es. 1500)." >&2
    exit 1
fi

if ! python3 -c "v = float('$SPEED'); assert 0.1 <= v <= 1.0" 2>/dev/null; then
    echo "⚠️ Valore -v (velocità) non valido: '$SPEED'. Deve essere un numero tra 0.1 e 1.0." >&2
    exit 1
fi

export ROBOT_SPEED_SCALE="$SPEED"
echo "$SPEED" > "$PROJECT_DIR/.sim_speed_scale"

echo "================================================================="
echo "♟️   AVVIO SIMULAZIONE SCACCHI UR5e (Gazebo Sim + MoveIt 2)   ♟️"
echo "    Stockfish Elo: $ELO | Velocità robot: ${SPEED}x"
echo "================================================================="

# 1. Abilita accesso grafico al server X11
echo "🖥️  Configurazione server grafico X11..."
xhost +local:root > /dev/null 2>&1 || true

# 2. Controllo e avvio container Docker
rm -f "$PROJECT_DIR/detected_chessboard_pose.json"
if ! docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "📦 Creazione ed avvio nuovo container Docker '${CONTAINER_NAME}'..."
    docker run -d \
        --name "$CONTAINER_NAME" \
        --net=host \
        --ipc=host \
        --privileged \
        -e DISPLAY="${DISPLAY:-:0}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$PROJECT_DIR":/workspace/ChessUr5e \
        -w /workspace/ChessUr5e \
        "$IMAGE_NAME" sleep infinity
else
    echo "🔄 Pulizia e riavvio container '${CONTAINER_NAME}'..."
    docker restart "$CONTAINER_NAME" > /dev/null
fi

# 2b. Verifica ed eventuale rebuild colcon dentro Docker se install/ è mancante o non aggiornata
echo "🔍 Verifica build ROS 2 nel container..."
docker exec "$CONTAINER_NAME" bash -c "
    set -e
    MARKER='install/robot_arms/share/robot_arms/package.xml'
    NEED_BUILD=false
    if [ '$FORCE_BUILD' = 'true' ] || [ ! -f 'install/setup.bash' ] || [ ! -f \"\$MARKER\" ]; then
        NEED_BUILD=true
    elif [ ! -e 'install/robot_arms/lib/robot_arms/moveit_uci_mover.py' ] || \
         [ ! -e 'install/robot_arms/lib/robot_arms/camera_board_recognition_node.py' ]; then
        NEED_BUILD=true
    elif find src/robot_arms -type f -newer \"\$MARKER\" -print -quit | grep -q .; then
        NEED_BUILD=true
    fi
    if [ \"\$NEED_BUILD\" = 'true' ]; then
        echo '🔨 Aggiornamento build ROS 2 (colcon build --symlink-install)...'
        source /opt/ros/jazzy/setup.bash
        colcon build --symlink-install --paths src/robot_arms
    fi
"

# 3. Lancio di Gazebo + MoveIt 2 in background all'interno del container
echo "🚀 Avvio Gazebo Sim, robot UR5e, controller e MoveIt 2..."
docker exec -d -e DISPLAY="${DISPLAY:-:0}" "$CONTAINER_NAME" bash -c \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch robot_arms ur5e_moveit_gazebo.launch.py elo:=${ELO} > /tmp/sim_launch.log 2>&1"

# 4. Attesa inizializzazione controller
echo -n "⏳ Attesa attivazione controller ROS 2 (arm_controller, gripper_controller)..."
TIMEOUT=40
ELAPSED=0
READY=false

while [ $ELAPSED -lt $TIMEOUT ]; do
    sleep 2
    ELAPSED=$((ELAPSED + 2))
    echo -n "."

    # Verifica se i controller sono nello stato 'active'
    CTRL_STATUS=$(docker exec "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && ros2 control list_controllers 2>/dev/null" || true)

    if echo "$CTRL_STATUS" | grep -q "arm_controller" && \
       echo "$CTRL_STATUS" | grep -q "gripper_controller" && \
       echo "$CTRL_STATUS" | grep -q "joint_state_broadcaster"; then
        READY=true
        break
    fi
done
echo ""

if [ "$READY" = false ]; then
    echo "⚠️ Timeout durante l'attesa dei controller. Verifica i log con:"
    echo "   docker exec -it $CONTAINER_NAME cat /tmp/sim_launch.log"
    exit 1
fi

echo "✅ Gazebo e MoveIt 2 pronti!"

# 5. Schieramento di tutti i 32 pezzi sulla scacchiera
echo "♟️  Schieramento dei 32 pezzi sulle caselle (simulation/spawn_all.py)..."
docker exec "$CONTAINER_NAME" bash -c \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 simulation/spawn_all.py"

echo ""
echo "================================================================="
echo "🎉 SIMULAZIONE PRONTA E OPERATIVA A SCHERMO!"
echo "================================================================="
echo "Puoi inviare le mosse usando:"
echo "  • Mossa singola:     ./send_move.sh e2e4"
echo "  • Sequenza:          ./send_move.sh \"e2e4 e7e5 g1f3\""
echo "  • Console comandi:   ./send_move.sh"
echo ""
echo "Per arrestare la simulazione: ./stop_sim.sh"
echo "================================================================="

# Avvia direttamente l'interfaccia di gioco senza argomenti
exec "$PROJECT_DIR/send_move.sh"

