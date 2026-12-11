#!/usr/bin/env bash
set -e

# ==============================================================================
# Avvio ChessUr5e su ROBOT REALE + CAMERA REALE tramite Docker (senza Gazebo)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER_NAME="chess_ur5e_real"
IMAGE_NAME="ros2-jazzy-gazebo"

ELO=2000
SPEED=0.2
FORCE_BUILD=false
IMAGE_TOPIC="/camera/camera/color/image_raw"
CAMERA_INFO_TOPIC="/camera/camera/color/camera_info"
CAMERA_FRAME="hande_camera_color_optical_frame"
USE_OPTICAL_FRAME="true"

while getopts "d:v:bt:i:f:h" opt; do
    case "$opt" in
        d) ELO="$OPTARG" ;;
        v) SPEED="$OPTARG" ;;
        b) FORCE_BUILD=true ;;
        t) IMAGE_TOPIC="$OPTARG" ;;
        i) CAMERA_INFO_TOPIC="$OPTARG" ;;
        f) CAMERA_FRAME="$OPTARG" ;;
        h)
            echo "Uso: $0 [-d <elo>] [-v <velocita>] [-b] [-t <image_topic>] [-i <camera_info_topic>] [-f <camera_frame>]"
            echo "  -d <elo>                Punteggio Elo Stockfish (default: 2000, range: 1320-3190)"
            echo "  -v <velocita>           Velocità robot da 0.1 a 1.0 (default di sicurezza: 0.2)"
            echo "  -b                      Forza rebuild colcon dentro il container"
            echo "  -t <image_topic>        Topic RGB RealSense (default: $IMAGE_TOPIC)"
            echo "  -i <camera_info_topic>  Topic CameraInfo (default: $CAMERA_INFO_TOPIC)"
            echo "  -f <camera_frame>       Frame TF2 ottico camera (default: $CAMERA_FRAME)"
            exit 0
            ;;
        *)
            echo "Usa $0 -h per la lista delle opzioni." >&2
            exit 1
            ;;
    esac
done

if ! [[ "$ELO" =~ ^[0-9]+$ ]]; then
    echo "⚠️ Valore -d (Elo) non valido: '$ELO'." >&2
    exit 1
fi

if ! python3 -c "v = float('$SPEED'); assert 0.1 <= v <= 1.0" 2>/dev/null; then
    echo "⚠️ Valore -v (velocità) non valido: '$SPEED'. Deve essere tra 0.1 e 1.0." >&2
    exit 1
fi

export ROBOT_SPEED_SCALE="$SPEED"
echo "$SPEED" > "$PROJECT_DIR/.sim_speed_scale"

echo "================================================================="
echo "🤖  AVVIO CHESSUR5e SU ROBOT REALE (UR5e + RealSense D435)     🤖"
echo "    Stockfish Elo: $ELO | Velocità robot: ${SPEED}x (sicurezza)"
echo "    Topic camera:  $IMAGE_TOPIC"
echo "    Frame TF2:     $CAMERA_FRAME (optical=$USE_OPTICAL_FRAME)"
echo "================================================================="

# 1. Accesso X11 (utile se si vogliono aprire finestre/rviz dal container)
xhost +local:root > /dev/null 2>&1 || true

# 2. Avvio container Docker con rete host e accesso USB per RealSense
rm -f "$PROJECT_DIR/detected_chessboard_pose.json"
if ! docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "📦 Creazione e avvio container '${CONTAINER_NAME}' (con /dev/bus/usb e --net=host)..."
    docker run -d \
        --name "$CONTAINER_NAME" \
        --net=host \
        --ipc=host \
        --privileged \
        -e DISPLAY="${DISPLAY:-:0}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v /dev/bus/usb:/dev/bus/usb \
        -v "$PROJECT_DIR":/workspace/ChessUr5e \
        -w /workspace/ChessUr5e \
        "$IMAGE_NAME" sleep infinity
else
    echo "🔄 Riavvio container '${CONTAINER_NAME}'..."
    docker restart "$CONTAINER_NAME" > /dev/null
fi

# 3. Verifica / rebuild colcon nel container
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

# 4. Avvio nodi applicativi (Visione + Stockfish, use_sim_time=False, senza Gazebo)
echo "🚀 Avvio Visione D435 + Stockfish (ur5e_real_chess.launch.py)..."
docker exec -d -e DISPLAY="${DISPLAY:-:0}" "$CONTAINER_NAME" bash -c \
    "source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
     ros2 launch robot_arms ur5e_real_chess.launch.py \
       elo:=${ELO} \
       image_topic:=${IMAGE_TOPIC} \
       camera_info_topic:=${CAMERA_INFO_TOPIC} \
       camera_frame:=${CAMERA_FRAME} \
       use_optical_frame:=${USE_OPTICAL_FRAME} > /tmp/real_launch.log 2>&1"

sleep 2
echo ""
echo "================================================================="
echo "✅ NODI VISIONE E STOCKFISH AVVIATI IN '${CONTAINER_NAME}'!"
echo "   Log: docker exec -it ${CONTAINER_NAME} cat /tmp/real_launch.log"
echo ""
echo "⚠️  Assicurati che siano già attivi sul robot/rete:"
echo "   • ur_robot_driver + MoveIt 2 (/execute_trajectory, /move_action, /joint_states)"
echo "   • Driver pinza Robotiq Hand-E (/gripper_controller/follow_joint_trajectory)"
echo "   • Driver RealSense D435 (ros2 launch realsense2_camera rs_launch.py)"
echo "================================================================="
echo ""

# 5. Avvio interfaccia partita in modalità robot reale
exec "$PROJECT_DIR/send_move.sh" --real-robot
