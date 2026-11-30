"""Shared chess state, CAD gripper sizing, and UCI move parsing utilities."""
import os
import re
import struct
from typing import Dict, List, Optional, Tuple

import chess
import numpy as np


def read_stl_vertices(path: str) -> np.ndarray:
    """Read vertices from a binary or ASCII STL file (coordinates in mm)."""
    with open(path, "rb") as f:
        f.read(80)
        count_bytes = f.read(4)
        if len(count_bytes) < 4:
            raise ValueError(f"Invalid STL: {path}")
        n_tris = struct.unpack("<I", count_bytes)[0]
        f.seek(0, os.SEEK_END)
        if f.tell() == 84 + n_tris * 50:
            f.seek(84)
            data = np.fromfile(
                f,
                dtype=np.dtype([
                    ("normal", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("v3", "<3f4"), ("attr", "<u2"),
                ]),
                count=n_tris,
            )
            return np.vstack([data["v1"], data["v2"], data["v3"]])
        f.seek(0)
        pts = []
        for line in f:
            s = line.decode("utf-8", errors="ignore").strip()
            if s.startswith("vertex "):
                parts = s.split()
                pts.append([float(parts[1]), float(parts[2]), float(parts[3])])
        return np.array(pts, dtype=np.float32)


def compute_piece_gripper_cmds_from_cad(grasp_heights_m: Dict[str, float]) -> Dict[str, int]:
    """Compute Robotiq Hand-E closure command (0=open 50mm, 255=closed 0mm) from STL CAD meshes."""
    fallback_cmds = {
        "pawn": 176, "rook": 183, "knight": 168,
        "bishop": 165, "queen": 193, "king": 188,
    }
    mesh_files = {
        "pawn": "pedone_fide.stl", "rook": "torre_fide.stl", "knight": "cavallo_fide.stl",
        "bishop": "alfiere_fide.stl", "queen": "regina_fide.stl", "king": "re_fide.stl",
    }
    candidate_dirs = [os.path.join(os.getcwd(), "src", "robot_arms", "meshes", "scacchi")]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate_dirs.append(os.path.join(get_package_share_directory("robot_arms"), "meshes", "scacchi"))
    except Exception:
        pass

    meshes_dir = next((d for d in candidate_dirs if os.path.isdir(d)), None)
    if meshes_dir is None:
        return fallback_cmds

    cmds: Dict[str, int] = {}
    for ptype, fname in mesh_files.items():
        fpath = os.path.join(meshes_dir, fname)
        if not os.path.exists(fpath):
            cmds[ptype] = fallback_cmds[ptype]
            continue
        try:
            verts = read_stl_vertices(fpath)
            gz_mm = grasp_heights_m.get(ptype, 0.030) * 1000.0
            z_margin = 8.0 if ptype == "pawn" else 3.0
            mask = (verts[:, 2] >= gz_mm - z_margin) & (verts[:, 2] <= gz_mm + z_margin)
            vg = verts[mask] if np.any(mask) else verts
            dx = float(vg[:, 0].max() - vg[:, 0].min())
            dy = float(vg[:, 1].max() - vg[:, 1].min())
            width_mm = dy if ptype == "knight" else max(dx, dy)
            cmds[ptype] = max(0, min(255, int(round(255.0 * (1.0 - width_mm / 50.0)))))
        except Exception:
            cmds[ptype] = fallback_cmds[ptype]
    return cmds


def uci_square_to_row_col(sq_str: str) -> Tuple[int, int]:
    """Convert 'e2' -> (row=1, col=4) in 0-indexed board coordinates."""
    col = ord(sq_str[0].lower()) - ord("a")
    row = int(sq_str[1]) - 1
    if not (0 <= col <= 7 and 0 <= row <= 7):
        raise ValueError(f"Invalid algebraic square: {sq_str}")
    return row, col


def parse_uci_sequence(raw_input: str) -> List[str]:
    """Parse one or more UCI moves from CLI or interactive input."""
    tokens = [t.strip().lower() for t in re.split(r"[\s,;]+", raw_input.strip()) if t.strip()]
    moves: List[str] = []
    for tok in tokens:
        if len(tok) in (4, 5) and tok[0] in "abcdefgh" and tok[1] in "12345678" and tok[2] in "abcdefgh" and tok[3] in "12345678":
            moves.append(tok)
        elif re.fullmatch(r"([a-h][1-8]){2,}", tok):
            for i in range(0, len(tok), 4):
                moves.append(tok[i : i + 4])
        else:
            raise ValueError(f"Unrecognized UCI move: '{tok}' (expected e.g. 'e2e4' or 'e7e8q').")
    return moves


class ChessboardState:
    """Tracks physical Gazebo piece names per square, python-chess Board, and graveyard slots."""

    def __init__(self) -> None:
        self.game_board = chess.Board()
        self.board_state: Dict[str, Tuple[str, str, bool]] = {}
        self.captured_counts = {"white": 0, "black": 0}
        self.init_standard_map()

    def init_standard_map(self) -> None:
        self.board_state.clear()
        files = "abcdefgh"
        back_rank = [
            ("rook", 1), ("knight", 1), ("bishop", 1), ("queen", None),
            ("king", None), ("bishop", 2), ("knight", 2), ("rook", 2),
        ]
        for idx, f in enumerate(files):
            self.board_state[f"{f}2"] = (f"white_pawn_{idx}", "pawn", False)
            self.board_state[f"{f}7"] = (f"black_pawn_{idx}", "pawn", True)
            ptype, num = back_rank[idx]
            suffix = f"_{num}" if num is not None else ""
            self.board_state[f"{f}1"] = (f"white_{ptype}{suffix}", ptype, False)
            self.board_state[f"{f}8"] = (f"black_{ptype}{suffix}", ptype, True)

    CAPTURE_BOX_XY = (-0.23, -0.22)

    def get_capture_deposit_slot(self, is_black: bool) -> Tuple[float, float]:
        """Return the fixed 4x4x4 cm capture box (x, y) 15 cm beyond column H."""
        key = "black" if is_black else "white"
        self.captured_counts[key] += 1
        return self.CAPTURE_BOX_XY

    def resolve_move_plan(self, uci_move: str) -> dict:
        """Compute physical actions (capture, primary move, castling rook move) without mutating yet."""
        src_sq, dst_sq = uci_move[:2], uci_move[2:4]
        promo = uci_move[4].lower() if len(uci_move) == 5 else None
        if src_sq not in self.board_state:
            raise KeyError(f"No piece tracked on {src_sq}")

        src_name, src_type, src_black = self.board_state[src_sq]
        capture_sq: Optional[str] = None
        if dst_sq in self.board_state:
            capture_sq = dst_sq
        elif src_type == "pawn" and src_sq[0] != dst_sq[0]:
            ep_sq = f"{dst_sq[0]}{src_sq[1]}"
            if ep_sq in self.board_state:
                capture_sq = ep_sq

        rook_move: Optional[Tuple[str, str]] = None
        if src_type == "king":
            castling = {
                ("e1", "g1"): ("h1", "f1"), ("e1", "c1"): ("a1", "d1"),
                ("e8", "g8"): ("h8", "f8"), ("e8", "c8"): ("a8", "d8"),
            }
            rook_move = castling.get((src_sq, dst_sq))

        return {
            "src_sq": src_sq, "dst_sq": dst_sq, "promo": promo,
            "src_name": src_name, "src_type": src_type, "src_black": src_black,
            "capture_sq": capture_sq,
            "capture_info": self.board_state.get(capture_sq) if capture_sq else None,
            "rook_move": rook_move,
            "rook_info": self.board_state.get(rook_move[0]) if rook_move else None,
        }

    def commit_move(self, plan: dict, uci_move: str) -> None:
        """Commit a move to both board_state and python-chess game_board."""
        if plan["capture_sq"] and plan["capture_sq"] in self.board_state:
            del self.board_state[plan["capture_sq"]]

        src_sq, dst_sq = plan["src_sq"], plan["dst_sq"]
        piece_info = self.board_state.pop(src_sq)
        if plan["promo"]:
            promo_map = {"q": "queen", "r": "rook", "b": "bishop", "n": "knight"}
            piece_info = (piece_info[0], promo_map.get(plan["promo"], piece_info[1]), piece_info[2])
        self.board_state[dst_sq] = piece_info

        if plan["rook_move"] and plan["rook_move"][0] in self.board_state:
            r_src, r_dst = plan["rook_move"]
            self.board_state[r_dst] = self.board_state.pop(r_src)

        move_obj = chess.Move.from_uci(uci_move)
        if move_obj in self.game_board.legal_moves:
            self.game_board.push(move_obj)
        else:
            # Keep game_board synchronized even if human played out-of-order in manual tests
            try:
                self.game_board.push(move_obj)
            except Exception:
                pass
