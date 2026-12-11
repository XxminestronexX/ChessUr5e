#!/usr/bin/env bash
set -e

# ==============================================================================
# Avvio Simulazione Gazebo + MoveIt 2 NATIVA (SENZA DOCKER)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_VERSION="${ROS_DISTRO:-jazzy}"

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
            echo "  -b             Forza rebuild colcon in build_native/ e install_native/"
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

if [ ! -d "/opt/ros/$ROS_VERSION" ]; then
    if [ -d "/opt/ros/humble" ]; then
        ROS_VERSION="humble"
    fi
fi

echo "================================================================="
echo "♟️   AVVIO SIMULAZIONE SCACCHI UR5e (NATIVO - SENZA DOCKER)   ♟️"
echo "    Stockfish Elo: $ELO | Velocità robot: ${SPEED}x"
echo "================================================================="

# 1. Pulizia eventuali processi residui e configurazione X11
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
rm -f "$PROJECT_DIR/detected_chessboard_pose.json"

source "/opt/ros/${ROS_VERSION}/setup.bash"

NATIVE_BUILD_DIR="$PROJECT_DIR/build_native"
NATIVE_INSTALL_DIR="$PROJECT_DIR/install_native"
NATIVE_PKG_MARKER="$NATIVE_INSTALL_DIR/robot_arms/share/robot_arms/package.xml"

NEED_BUILD=false
if [ "$FORCE_BUILD" = true ] || [ ! -f "$NATIVE_INSTALL_DIR/setup.bash" ] || [ ! -f "$NATIVE_PKG_MARKER" ]; then
    NEED_BUILD=true
elif [ ! -e "$NATIVE_INSTALL_DIR/robot_arms/lib/robot_arms/moveit_uci_mover.py" ]; then
    NEED_BUILD=true
elif find "$PROJECT_DIR/src/robot_arms" -type f -newer "$NATIVE_PKG_MARKER" -print -quit | grep -q .; then
    NEED_BUILD=true
fi

if [ "$NEED_BUILD" = true ]; then
    echo "🔨 Aggiornamento build nativa (build_native/ -> install_native/)..."
    (cd "$PROJECT_DIR" && colcon build --symlink-install --build-base "$NATIVE_BUILD_DIR" --install-base "$NATIVE_INSTALL_DIR" --paths src/robot_arms)
fi

source "$NATIVE_INSTALL_DIR/setup.bash"

# Export percorso risorse Gazebo
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:$PROJECT_DIR/src:$NATIVE_INSTALL_DIR/share"

# 2. Lancio di Gazebo + MoveIt 2 in background
echo "🚀 Avvio Gazebo Sim, robot UR5e, controller e MoveIt 2..."
ros2 launch robot_arms ur5e_moveit_gazebo.launch.py elo:="${ELO}" > /tmp/sim_launch_native.log 2>&1 &
LAUNCH_PID=$!

# 3. Attesa inizializzazione controller
echo -n "⏳ Attesa attivazione controller ROS 2 (arm_controller, gripper_controller)..."
TIMEOUT=40
ELAPSED=0
READY=false

while [ $ELAPSED -lt $TIMEOUT ]; do
    sleep 2
    ELAPSED=$((ELAPSED + 2))
    echo -n "."
    CTRL_STATUS=$(ros2 control list_controllers 2>/dev/null || true)
    if echo "$CTRL_STATUS" | grep -q "arm_controller" && \
       echo "$CTRL_STATUS" | grep -q "gripper_controller" && \
       echo "$CTRL_STATUS" | grep -q "joint_state_broadcaster"; then
        READY=true
        break
    fi
done
echo ""

if [ "$READY" = false ]; then
    echo "⚠️ Timeout durante l'attesa dei controller. Controlla il log: /tmp/sim_launch_native.log"
    exit 1
fi

echo "✅ Gazebo e MoveIt 2 pronti!"

# 4. Schieramento di tutti i 32 pezzi sulla scacchiera
echo "♟️  Schieramento dei 32 pezzi sulle caselle (simulation/spawn_all.py)..."
python3 "$PROJECT_DIR/simulation/spawn_all.py"

echo ""
echo "================================================================="
echo "🎉 SIMULAZIONE NATIVA PRONTA E OPERATIVA A SCHERMO!"
echo "================================================================="
echo "Puoi inviare le mosse usando:"
echo "  • Mossa singola:     ./send_move_native.sh e2e4"
echo "  • Sequenza:          ./send_move_native.sh \"e2e4 e7e5 g1f3\""
echo "  • Console comandi:   ./send_move_native.sh"
echo ""
echo "Per monitorare il FEN in un'altra shell:"
echo "  ros2 topic echo /chessboard/detected_fen"
echo "================================================================="

# 5. Avvia direttamente l'interfaccia di gioco senza argomenti
exec "$PROJECT_DIR/send_move_native.sh"
