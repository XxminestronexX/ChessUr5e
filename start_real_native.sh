#!/usr/bin/env bash
set -e

# ==============================================================================
# Avvio ChessUr5e su ROBOT REALE + CAMERA REALE NATIVAMENTE (SENZA DOCKER)
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_VERSION="${ROS_DISTRO:-jazzy}"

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
            echo "  -b                      Forza rebuild colcon in build_native/ e install_native/"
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

if [ ! -d "/opt/ros/$ROS_VERSION" ]; then
    if [ -d "/opt/ros/humble" ]; then
        ROS_VERSION="humble"
    fi
fi

echo "================================================================="
echo "🤖  AVVIO CHESSUR5e SU ROBOT REALE (NATIVO - SENZA DOCKER)     🤖"
echo "    ROS 2:         $ROS_VERSION"
echo "    Stockfish Elo: $ELO | Velocità robot: ${SPEED}x (sicurezza)"
echo "    Topic camera:  $IMAGE_TOPIC"
echo "    Frame TF2:     $CAMERA_FRAME (optical=$USE_OPTICAL_FRAME)"
echo "================================================================="

# 1. Pulizia eventuali nodi ChessUr5e residui
pkill -f "ur5e_real_chess.launch.py" > /dev/null 2>&1 || true
pkill -f "camera_board_recognition_node.py" > /dev/null 2>&1 || true
pkill -f "stockfish_node.py" > /dev/null 2>&1 || true
sleep 1

rm -f "$PROJECT_DIR/detected_chessboard_pose.json"

source "/opt/ros/${ROS_VERSION}/setup.bash"

# 2. Verifica / rebuild colcon in build_native/ e install_native/
NATIVE_BUILD_DIR="$PROJECT_DIR/build_native"
NATIVE_INSTALL_DIR="$PROJECT_DIR/install_native"
NATIVE_PKG_MARKER="$NATIVE_INSTALL_DIR/robot_arms/share/robot_arms/package.xml"

NEED_BUILD=false
if [ "$FORCE_BUILD" = true ] || [ ! -f "$NATIVE_INSTALL_DIR/setup.bash" ] || [ ! -f "$NATIVE_PKG_MARKER" ]; then
    NEED_BUILD=true
elif [ ! -e "$NATIVE_INSTALL_DIR/robot_arms/lib/robot_arms/moveit_uci_mover.py" ] || \
     [ ! -e "$NATIVE_INSTALL_DIR/robot_arms/lib/robot_arms/camera_board_recognition_node.py" ]; then
    NEED_BUILD=true
elif find "$PROJECT_DIR/src/robot_arms" -type f -newer "$NATIVE_PKG_MARKER" -print -quit | grep -q .; then
    NEED_BUILD=true
fi

if [ "$NEED_BUILD" = true ]; then
    echo "🔨 Aggiornamento build nativa (build_native/ -> install_native/)..."
    (cd "$PROJECT_DIR" && colcon build --symlink-install --build-base "$NATIVE_BUILD_DIR" --install-base "$NATIVE_INSTALL_DIR" --paths src/robot_arms)
fi

source "$NATIVE_INSTALL_DIR/setup.bash"

# 3. Avvio nodi applicativi (Visione + Stockfish, use_sim_time=False, senza Gazebo)
echo "🚀 Avvio Visione D435 + Stockfish (ur5e_real_chess.launch.py)..."
ros2 launch robot_arms ur5e_real_chess.launch.py \
    elo:="${ELO}" \
    image_topic:="${IMAGE_TOPIC}" \
    camera_info_topic:="${CAMERA_INFO_TOPIC}" \
    camera_frame:="${CAMERA_FRAME}" \
    use_optical_frame:="${USE_OPTICAL_FRAME}" > /tmp/real_launch_native.log 2>&1 &

sleep 2
echo ""
echo "================================================================="
echo "✅ NODI VISIONE E STOCKFISH AVVIATI NATIVAMENTE!"
echo "   Log: /tmp/real_launch_native.log"
echo ""
echo "⚠️  Assicurati che siano già attivi sul robot/rete:"
echo "   • ur_robot_driver + MoveIt 2 (/execute_trajectory, /move_action, /joint_states)"
echo "   • Driver pinza Robotiq Hand-E (/gripper_controller/follow_joint_trajectory)"
echo "   • Driver RealSense D435 (ros2 launch realsense2_camera rs_launch.py)"
echo "================================================================="
echo ""

# 4. Avvio interfaccia partita in modalità robot reale
exec "$PROJECT_DIR/send_move_native.sh" --real-robot
