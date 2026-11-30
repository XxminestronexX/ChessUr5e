#!/usr/bin/env bash

# ==============================================================================
# Script per visualizzare in tempo reale il FEN e la scacchiera da ChessQueries
# ==============================================================================

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$PROJECT_DIR/_common.sh"

detect_mode "${1:-}"

echo "================================================================="
echo "♟️  MONITOR FEN CHESSQUERIES (Intel RealSense D435)  ♟️"
echo "================================================================="
echo "In ascolto del topic ROS 2: /chessboard/detected_fen..."
echo "A fine di ogni mossa, il nuovo FEN riconosciuto verrà mostrato qui."
echo "(Premi Ctrl+C per uscire)"
echo "================================================================="

WATCH_PY='
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time

def print_board(fen):
    board_part = fen.split()[0]
    rows = board_part.split("/")
    print("\033[2J\033[H")
    print("=================================================================")
    print("♟️   CHESSQUERIES REAL-TIME RECOGNITION (D435 CAMERA VIEW)   ♟️")
    print("=================================================================")
    print(f"🕒 Timestamp: {time.strftime(\"%H:%M:%S\")}")
    print(f"📋 FEN Rilevato:\n   \033[1;32m{fen}\033[0m\n")
    print("       a   b   c   d   e   f   g   h")
    print("     +---+---+---+---+---+---+---+---+")
    for idx, row in enumerate(rows):
        rank = 8 - idx
        line = f"   {rank} |"
        for char in row:
            if char.isdigit():
                line += " . |" * int(char)
            else:
                line += f" {char} |"
        print(line + f" {rank}")
        print("     +---+---+---+---+---+---+---+---+")
    print("       a   b   c   d   e   f   g   h")
    print("=================================================================")
    print("In attesa del prossimo scatto della telecamera in posa Home...")

rclpy.init()
node = Node("fen_watcher")
sub = node.create_subscription(String, "/chessboard/detected_fen", lambda msg: print_board(msg.data), 10)
print("⏳ In attesa del primo riconoscimento...")
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
node.destroy_node()
rclpy.shutdown()
'

if [ "$MODE" = "docker" ]; then
    docker exec $DOCKER_FLAGS "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -c '$WATCH_PY'"
else
    source_ros_env
    python3 -c "$WATCH_PY"
fi
