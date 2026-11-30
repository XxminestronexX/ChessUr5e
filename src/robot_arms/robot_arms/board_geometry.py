"""Shared chessboard geometry, pose resolution, and Gazebo spawning helpers."""
import json
import math
import os
import re
import subprocess
from typing import Dict, Optional, Tuple

import chess
from ament_index_python.packages import get_package_share_directory

SQUARE_SIZE = 0.05875
A1_X = 0.21290
A1_Y = 0.21745
A1_REL_ARUCO_X = -0.06710
A1_REL_ARUCO_Y = -0.01255
ARUCO_LOCAL_X = 0.28
ARUCO_LOCAL_Y = 0.23
ARUCO_LOCAL_Z = 0.0012
BOARD_TOP_Z = 0.0112
PIECE_YAW_OFFSET = 1.5708
DEFAULT_BOARD_POSE = (-0.58, -0.22, 1.0098, 3.14159)

_PIECE_TYPE_NAMES = {
    chess.PAWN: "pawn",
    chess.ROOK: "rook",
    chess.KNIGHT: "knight",
    chess.BISHOP: "bishop",
    chess.QUEEN: "queen",
    chess.KING: "king",
}


def resolve_pose_json_path() -> str:
    """Resolve detected_chessboard_pose.json path across native and Docker modes."""
    env_path = os.environ.get("CHESS_POSE_FILE")
    if env_path:
        return env_path
    cwd_path = os.path.join(os.getcwd(), "detected_chessboard_pose.json")
    if os.path.exists(cwd_path):
        return cwd_path
    docker_path = "/workspace/ChessUr5e/detected_chessboard_pose.json"
    if os.path.exists(os.path.dirname(docker_path)):
        return docker_path
    return cwd_path


def _normalize_world_z(z: float) -> float:
    return z + 1.0 if z < 0.5 else z


def get_chessboard_gazebo_pose() -> Tuple[float, float, float, float]:
    """Read the true world pose of the chessboard directly from Gazebo."""
    for cmd in (
        ["gz", "model", "-m", "chessboard", "-p"],
        ["ign", "model", "-m", "chessboard", "-p"],
        ["gz", "model", "-m", "chessboard"],
        ["ign", "model", "-m", "chessboard"],
    ):
        try:
            output = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, text=True)
            lines = output.splitlines()
            for i, line in enumerate(lines):
                if "Pose" in line and i + 2 < len(lines):
                    xyz = [float(n) for n in re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", lines[i + 1])]
                    rpy = [float(n) for n in re.findall(r"[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?", lines[i + 2])]
                    if len(xyz) >= 3 and len(rpy) >= 3:
                        return xyz[0], xyz[1], xyz[2], rpy[2]
        except Exception:
            continue
    return DEFAULT_BOARD_POSE


def get_vision_detected_pose() -> Optional[dict]:
    """Read the latest vision-detected chessboard & ArUco pose JSON."""
    json_path = resolve_pose_json_path()
    if os.path.exists(json_path):
        try:
            with open(json_path, "r") as f:
                return json.load(f)
        except Exception:
            return None
    return None


def is_aruco_currently_detected() -> bool:
    data = get_vision_detected_pose()
    return bool(data and data.get("detected", False) is True)


def get_chessboard_world_pose() -> Tuple[float, float, float, float]:
    data = get_vision_detected_pose()
    if data and "chessboard" in data:
        cb = data["chessboard"]
        return cb["x"], cb["y"], _normalize_world_z(cb["z"]), cb["yaw"]
    return DEFAULT_BOARD_POSE


def get_aruco_world_pose() -> Tuple[float, float, float, float]:
    data = get_vision_detected_pose()
    if data and "aruco" in data:
        ar = data["aruco"]
        return ar["x"], ar["y"], _normalize_world_z(ar["z"]), ar["yaw"]

    cx, cy, cz_gz, cb_yaw = get_chessboard_gazebo_pose()
    ax = cx + ARUCO_LOCAL_X * math.cos(cb_yaw) - ARUCO_LOCAL_Y * math.sin(cb_yaw)
    ay = cy + ARUCO_LOCAL_X * math.sin(cb_yaw) + ARUCO_LOCAL_Y * math.cos(cb_yaw)
    return ax, ay, cz_gz + ARUCO_LOCAL_Z, cb_yaw


def get_photo_shoot_world_pose() -> Tuple[float, float, float, Tuple[float, float, float, float]]:
    """Compute overhead camera-home pose anchored rigidly to the ArUco marker."""
    ax, ay, az_world, cb_yaw = get_aruco_world_pose()
    dx, dy, dz = -0.08, -0.23, 0.48
    px = ax + dx * math.cos(cb_yaw) - dy * math.sin(cb_yaw)
    py = ay + dx * math.sin(cb_yaw) + dy * math.cos(cb_yaw)
    robot_az = az_world - 1.0 if az_world > 0.5 else az_world
    pz_robot = robot_az + dz

    ee_yaw = cb_yaw - math.pi / 2.0
    return px, py, pz_robot, (math.cos(ee_yaw / 2.0), math.sin(ee_yaw / 2.0), 0.0, 0.0)


def get_square_world_pose(col: int, row: int) -> Tuple[float, float, float]:
    """Compute (gx, gy, board_top_z) of square (col, row) anchored to ArUco ID 0."""
    ax, ay, _, ar_yaw = get_aruco_world_pose()
    lx = A1_REL_ARUCO_X - col * SQUARE_SIZE
    ly = A1_REL_ARUCO_Y - row * SQUARE_SIZE
    gx = ax + lx * math.cos(ar_yaw) - ly * math.sin(ar_yaw)
    gy = ay + lx * math.sin(ar_yaw) + ly * math.cos(ar_yaw)
    return gx, gy, BOARD_TOP_Z


def square_pose_from_board_center(
    cx: float, cy: float, cz: float, cb_yaw: float, row: int, col: int, is_black: bool
) -> Tuple[float, float, float, float]:
    """Compute Gazebo world (gx, gy, gz, yaw) of a piece on (row, col) from board center."""
    lx = A1_X - col * SQUARE_SIZE
    ly = A1_Y - row * SQUARE_SIZE
    gx = cx + lx * math.cos(cb_yaw) - ly * math.sin(cb_yaw)
    gy = cy + lx * math.sin(cb_yaw) + ly * math.cos(cb_yaw)
    yaw = cb_yaw + PIECE_YAW_OFFSET + (math.pi if is_black else 0.0)
    return gx, gy, cz + 0.0014, yaw


def board_to_gazebo_names(board: chess.Board) -> Dict[str, Tuple[int, int, bool]]:
    """Map a python-chess Board to Gazebo entity names -> (row, col, is_black) without collisions."""
    counts: Dict[Tuple[bool, int], int] = {}
    result: Dict[str, Tuple[int, int, bool]] = {}
    for sq in chess.SQUARES:
        piece = board.piece_at(sq)
        if not piece:
            continue
        row = chess.square_rank(sq)
        col = chess.square_file(sq)
        is_black = piece.color == chess.BLACK
        color_str = "black" if is_black else "white"
        ptype = _PIECE_TYPE_NAMES[piece.piece_type]
        idx = counts.get((is_black, piece.piece_type), 0)
        counts[(is_black, piece.piece_type)] = idx + 1

        if piece.piece_type == chess.PAWN:
            name = f"{color_str}_{ptype}_{idx}"
        elif piece.piece_type in (chess.KING, chess.QUEEN) and idx == 0:
            name = f"{color_str}_{ptype}"
        else:
            name = f"{color_str}_{ptype}_{idx + 1}"
        result[name] = (row, col, is_black)
    return result


def spawn_piece(name: str, row: int, col: int, mesh: str, color: str, piece_type: str, is_black: bool) -> None:
    """Spawn a single chess piece in Gazebo via ros_gz_sim create."""
    pkg_share = get_package_share_directory("robot_arms")
    xacro_path = os.path.join(pkg_share, "urdf", "chess_piece.urdf.xacro")
    cx, cy, cz, cb_yaw = get_chessboard_gazebo_pose()
    gx, gy, spawn_z, yaw = square_pose_from_board_center(cx, cy, cz, cb_yaw, row, col, is_black)

    urdf_xml = subprocess.check_output(
        ["xacro", xacro_path, f"mesh_name:={mesh}", f"color_rgba:={color}", f"piece_type:={piece_type}"],
        text=True,
    )
    subprocess.run(
        [
            "ros2", "run", "ros_gz_sim", "create",
            "-name", name,
            "-string", urdf_xml,
            "-x", str(gx), "-y", str(gy), "-z", str(spawn_z), "-Y", str(yaw),
        ],
        stdout=subprocess.DEVNULL,
        check=True,
    )
