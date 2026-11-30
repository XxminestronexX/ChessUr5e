#!/usr/bin/env bash
set -e

# ==============================================================================
# Script di avvio simulazione Gazebo Sim + MoveIt 2 (Docker default o --native)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$PROJECT_DIR/_common.sh"

MODE="docker"
ELO=2000
SPEED=1.0

usage() {
    echo "Uso: $0 [--native|--docker] [-d <elo>] [-v <velocita>]"
    echo "  --native       Avvia in ambiente ROS 2 nativo (senza Docker)"
    echo "  --docker       Avvia nel container Docker (default)"
    echo "  -d <elo>       Punteggio Elo Stockfish (default: 2000, range Stockfish: 1320-3190)"
    echo "  -v <velocita>  Percentuale velocità robot da 0.1 a 1.0 (default: 1.0)"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --native) MODE="native"; shift ;;
        --docker) MODE="docker"; shift ;;
        -d)
            ELO="${2:-}"
            shift 2
            ;;
        -v)
            SPEED="${2:-}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage >&2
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
rm -f "$PROJECT_DIR/detected_chessboard_pose.json"

echo "================================================================="
echo "♟️   AVVIO SIMULAZIONE SCACCHI UR5e (${MODE^^})   ♟️"
echo "    Stockfish Elo: $ELO | Velocità robot: ${SPEED}x"
echo "================================================================="

if [ "$MODE" = "docker" ]; then
    echo "🖥️  Configurazione server grafico X11..."
    xhost +local:root > /dev/null 2>&1 || true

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

    echo "🚀 Avvio Gazebo Sim, robot UR5e, controller e MoveIt 2..."
    docker exec -d -e DISPLAY="${DISPLAY:-:0}" "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 launch robot_arms ur5e_moveit_gazebo.launch.py elo:=${ELO} > /tmp/sim_launch.log 2>&1"

    if ! wait_for_controllers docker 40; then
        echo "⚠️ Timeout durante l'attesa dei controller. Verifica i log con:"
        echo "   docker exec -it $CONTAINER_NAME cat /tmp/sim_launch.log"
        exit 1
    fi

    echo "✅ Gazebo e MoveIt 2 pronti!"
    echo "♟️  Schieramento dei 32 pezzi sulle caselle (spawn_chess_pieces.py)..."
    docker exec "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && source install/setup.bash && ros2 run robot_arms spawn_chess_pieces.py --type all"
else
    echo "🧹 Pulizia eventuali sessioni precedenti..."
    pkill -f "ur5e_moveit_gazebo.launch.py" > /dev/null 2>&1 || true
    pkill -f "gz sim" > /dev/null 2>&1 || true
    pkill -f "move_group" > /dev/null 2>&1 || true
    pkill -f "camera_board_recognition_node.py" > /dev/null 2>&1 || true
    pkill -f "stockfish_node.py" > /dev/null 2>&1 || true
    pkill -f "parameter_bridge" > /dev/null 2>&1 || true
    pkill -f "robot_state_publisher" > /dev/null 2>&1 || true
    pkill -f "rqt_image_view" > /dev/null 2>&1 || true
    sleep 1

    export DISPLAY="${DISPLAY:-:0}"
    source_ros_env
    export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}:$PROJECT_DIR/src:$PROJECT_DIR/install/share"

    echo "🚀 Avvio Gazebo Sim, robot UR5e, controller e MoveIt 2..."
    ros2 launch robot_arms ur5e_moveit_gazebo.launch.py elo:="${ELO}" > /tmp/sim_launch_native.log 2>&1 &

    if ! wait_for_controllers native 40; then
        echo "⚠️ Timeout durante l'attesa dei controller. Controlla il log: /tmp/sim_launch_native.log"
        exit 1
    fi

    echo "✅ Gazebo e MoveIt 2 pronti!"
    echo "♟️  Schieramento dei 32 pezzi sulle caselle (spawn_chess_pieces.py)..."
    ros2 run robot_arms spawn_chess_pieces.py --type all
fi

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

exec "$PROJECT_DIR/send_move.sh" "--${MODE}"
