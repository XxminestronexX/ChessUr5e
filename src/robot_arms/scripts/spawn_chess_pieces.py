#!/usr/bin/env python3
"""Spawn chess pieces in Gazebo and optionally reset the starting FEN."""
import argparse
import json
import logging
import os
from typing import List, Tuple

import chess

from robot_arms.board_geometry import resolve_pose_json_path, spawn_piece

logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
logger = logging.getLogger(__name__)

WHITE_COLOR = "1 1 1 1"
BLACK_COLOR = "0.15 0.15 0.15 1"

PieceSpec = Tuple[str, int, int, str, str, str, bool]


def _pawns_specs() -> List[PieceSpec]:
    specs: List[PieceSpec] = []
    for col in range(8):
        specs.append((f"white_pawn_{col}", 1, col, "pedone_fide.stl", WHITE_COLOR, "p", False))
    for col in range(8):
        specs.append((f"black_pawn_{col}", 6, col, "pedone_fide.stl", BLACK_COLOR, "p", True))
    return specs


def _symmetric_pair_specs(
    base_name: str, cols: Tuple[int, int], mesh: str, piece_type: str
) -> List[PieceSpec]:
    specs: List[PieceSpec] = []
    for row, prefix, color, is_black in (
        (0, "white", WHITE_COLOR, False),
        (7, "black", BLACK_COLOR, True),
    ):
        for idx, col in enumerate(cols, start=1):
            specs.append((f"{prefix}_{base_name}_{idx}", row, col, mesh, color, piece_type, is_black))
    return specs


def _royalty_specs() -> List[PieceSpec]:
    return [
        ("white_queen", 0, 3, "regina_fide.stl", WHITE_COLOR, "q", False),
        ("white_king", 0, 4, "re_fide.stl", WHITE_COLOR, "k", False),
        ("black_queen", 7, 3, "regina_fide.stl", BLACK_COLOR, "q", True),
        ("black_king", 7, 4, "re_fide.stl", BLACK_COLOR, "k", True),
    ]


PIECE_GROUPS = {
    "pawns": _pawns_specs,
    "rooks": lambda: _symmetric_pair_specs("rook", (0, 7), "torre_fide.stl", "r"),
    "knights": lambda: _symmetric_pair_specs("knight", (1, 6), "cavallo_fide.stl", "n"),
    "bishops": lambda: _symmetric_pair_specs("bishop", (2, 5), "alfiere_fide.stl", "b"),
    "royalty": _royalty_specs,
}


def reset_starting_fen() -> None:
    """Reset latest_fen in detected_chessboard_pose.json to chess.STARTING_FEN."""
    pose_file = resolve_pose_json_path()
    if not os.path.exists(pose_file):
        logger.info("Pose file %s does not exist yet; skipping FEN reset.", pose_file)
        return
    try:
        with open(pose_file, "r") as f:
            data = json.load(f)
        data["latest_fen"] = chess.STARTING_FEN
        with open(pose_file, "w") as f:
            json.dump(data, f, indent=2)
        logger.info("Reset latest_fen to STARTING_FEN in %s", pose_file)
    except Exception as exc:
        logger.error("Failed to reset latest_fen in %s: %s", pose_file, exc)


def spawn_group(group_name: str) -> None:
    """Spawn all pieces belonging to the specified group."""
    specs = PIECE_GROUPS[group_name]()
    logger.info("Spawning %s (%d pieces)...", group_name, len(specs))
    for name, row, col, mesh, color, piece_type, is_black in specs:
        spawn_piece(name, row, col, mesh, color, piece_type, is_black)


def main() -> None:
    parser = argparse.ArgumentParser(description="Spawn chess pieces in Gazebo.")
    parser.add_argument(
        "--type",
        choices=["all", "pawns", "rooks", "knights", "bishops", "royalty"],
        default="all",
        help="Piece group to spawn (default: all)",
    )
    args = parser.parse_args()

    if args.type == "all":
        for group in ("pawns", "rooks", "knights", "bishops", "royalty"):
            spawn_group(group)
        reset_starting_fen()
    else:
        spawn_group(args.type)


if __name__ == "__main__":
    main()
