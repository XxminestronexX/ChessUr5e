"""Shared OpenCV, ArUco pose estimation, image rectification, and FEN reconciliation helpers."""
from typing import Dict, Optional, Tuple

import chess
import cv2
import numpy as np
from sensor_msgs.msg import Image


def ros_image_to_cv2(msg: Image) -> np.ndarray:
    """Convert sensor_msgs/Image to BGR uint8 ndarray, respecting row stride and alpha channels."""
    enc = msg.encoding.lower()
    channels = 4 if enc in ("rgba8", "bgra8") else (1 if enc == "mono8" else 3)
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    expected_min = msg.height * msg.step
    if msg.step > msg.width * channels and raw.size >= expected_min:
        img = raw[:expected_min].reshape((msg.height, msg.step))[:, : msg.width * channels]
        img = img.reshape((msg.height, msg.width, channels)) if channels > 1 else img.reshape((msg.height, msg.width))
    else:
        shape = (msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width)
        img = raw.reshape(shape)

    if enc == "rgb8":
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if enc == "mono8":
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img.copy()


def make_camera_matrix(w: int, h: int, hfov: float = 1.45) -> Tuple[np.ndarray, np.ndarray]:
    """Build pinhole camera intrinsic matrix K and zero distortion vector."""
    fx = (w / 2.0) / np.tan(hfov / 2.0)
    K = np.array([[fx, 0.0, w / 2.0], [0.0, fx, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return K, np.zeros((5, 1), dtype=np.float64)


def detect_aruco_markers(img: np.ndarray, detector, aruco_dict, aruco_params):
    """OpenCV version-agnostic ArUco marker detection."""
    if detector is not None:
        return detector.detectMarkers(img)
    return cv2.aruco.detectMarkers(img, aruco_dict, parameters=aruco_params)


def estimate_single_marker_pose(corner: np.ndarray, K: np.ndarray, dist: np.ndarray, marker_size: float):
    """Estimate (rvec, tvec) of a single square ArUco marker via solvePnP."""
    half = marker_size / 2.0
    obj_pts = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float32,
    )
    ok, rvec, tvec = cv2.solvePnP(obj_pts, corner.astype(np.float32), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise RuntimeError("solvePnP failed for ArUco marker")
    return rvec.reshape(1, 3), tvec.reshape(1, 3)


def rectify_board_image(
    img: np.ndarray,
    aruco_rvec: np.ndarray,
    aruco_tvec: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    crop_path: Optional[str] = None,
) -> Optional[np.ndarray]:
    """Warp perspective to a 644x644 top-down board crop with LAB CLAHE enhancement."""
    board_corners_3d = np.array(
        [
            [-0.015, -0.505, 0.0],
            [-0.015, -0.025, 0.0],
            [0.465, -0.025, 0.0],
            [0.465, -0.505, 0.0],
        ],
        dtype=np.float32,
    )
    img_pts, _ = cv2.projectPoints(board_corners_3d, aruco_rvec, aruco_tvec, K, dist)
    src_pts = img_pts.reshape(4, 2).astype(np.float32)

    if np.any(src_pts < -1500) or np.any(src_pts > max(img.shape[:2]) + 1500):
        return None

    dst_pts = np.array([[0, 0], [644, 0], [644, 644], [0, 644]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src_pts, dst_pts)
    # board_corners_3d maps [h1, a1, a8, h8]; rotate 180 deg to standard White-at-bottom [a8, h8, h1, a1]
    warped = cv2.rotate(cv2.warpPerspective(img, M, (644, 644)), cv2.ROTATE_180)

    lab = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB)
    l_ch, a_ch, b_ch = cv2.split(lab)
    l_clahe = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8)).apply(l_ch)
    enhanced = cv2.cvtColor(cv2.merge((l_clahe, a_ch, b_ch)), cv2.COLOR_LAB2BGR)

    if crop_path:
        cv2.imwrite(crop_path, enhanced)
    return enhanced


def extract_visual_occupancy(rectified_img: Optional[np.ndarray]) -> Optional[Dict[int, bool]]:
    """Classify each of the 64 squares as occupied (True) or empty (False) via central pixel std."""
    if rectified_img is None or rectified_img.shape[0] < 644 or rectified_img.shape[1] < 644:
        return None
    gray = cv2.cvtColor(rectified_img, cv2.COLOR_BGR2GRAY)
    margin = 0.0
    sq_px = (644.0 - 2.0 * margin) / 8.0
    occupancy: Dict[int, bool] = {}
    for row_top in range(8):
        for col in range(8):
            cx = int(margin + (col + 0.5) * sq_px)
            cy = int(margin + (row_top + 0.5) * sq_px)
            patch = gray[max(0, cy - 15) : min(644, cy + 15), max(0, cx - 15) : min(644, cx + 15)]
            if patch.size == 0:
                return None
            occupancy[chess.square(col, 7 - row_top)] = bool(np.std(patch) > 8.0)
    return occupancy


class FenReconciler:
    """Reconciles raw ChessQueries FEN predictions against legal moves and physical occupancy."""

    def __init__(self) -> None:
        self.confirmed_occupancy: Optional[Dict[int, bool]] = None

    @staticmethod
    def _board_occupancy(board: chess.Board) -> Dict[int, bool]:
        return {sq: (board.piece_at(sq) is not None) for sq in chess.SQUARES}

    @staticmethod
    def _board_similarity(b1: chess.Board, b2: chess.Board) -> int:
        score = 0
        for sq in chess.SQUARES:
            p1, p2 = b1.piece_at(sq), b2.piece_at(sq)
            if p1 == p2:
                score += 2
            elif (p1 is None) == (p2 is None):
                score += 1
        return score

    def reconcile(
        self,
        prev_fen: str,
        detected_fen: str,
        visual_occupancy: Optional[Dict[int, bool]],
        logger=None,
    ) -> Tuple[str, str]:
        """Return (reconciled_fen, detected_uci_move)."""
        try:
            b_prev = chess.Board(prev_fen)
            b_det = chess.Board(detected_fen.split()[0] + " w - - 0 1")
        except Exception:
            return detected_fen, ""

        prev_occ = self.confirmed_occupancy if self.confirmed_occupancy is not None else self._board_occupancy(b_prev)

        # Level 1: physical occupancy matching against legal moves (with ChessQueries similarity tie-breaker)
        if visual_occupancy is not None and prev_occ != visual_occupancy:
            dep_squares = [sq for sq in chess.SQUARES if prev_occ[sq] and not visual_occupancy[sq]]
            arr_squares = [sq for sq in chess.SQUARES if not prev_occ[sq] and visual_occupancy[sq]]

            best_occ_board = None
            best_occ_move = None
            best_occ_score = -1
            best_occ_sim = -1

            for move in b_prev.legal_moves:
                b_test = b_prev.copy()
                b_test.push(move)
                score = sum(1 for sq in chess.SQUARES if (b_test.piece_at(sq) is not None) == visual_occupancy[sq])
                if move.from_square in dep_squares:
                    score += 3
                if move.to_square in arr_squares:
                    score += 3
                sim = self._board_similarity(b_test, b_det)
                if score > best_occ_score or (score == best_occ_score and sim > best_occ_sim):
                    best_occ_score = score
                    best_occ_sim = sim
                    best_occ_board = b_test
                    best_occ_move = move

            if best_occ_board is not None and best_occ_score >= 60:
                if logger:
                    logger.info(f"[Vision Occupancy] Legal move '{best_occ_move.uci()}' (score {best_occ_score}/70, sim {best_occ_sim}/128)")
                self.confirmed_occupancy = self._board_occupancy(best_occ_board)
                return best_occ_board.fen(), best_occ_move.uci()

        # Level 3: ChessQueries visual similarity fallback
        prev_sim = self._board_similarity(b_prev, b_det)
        best_move, best_board, best_sim = None, None, -1
        for move in b_prev.legal_moves:
            b_test = b_prev.copy()
            b_test.push(move)
            sim = self._board_similarity(b_test, b_det)
            if sim > best_sim:
                best_sim, best_move, best_board = sim, move, b_test

        if best_board is not None and best_sim > prev_sim and best_sim >= 100:
            if logger:
                logger.info(f"[Vision AI] Legal move '{best_move.uci()}' (sim {best_sim}/128 > prev {prev_sim}/128)")
            self.confirmed_occupancy = self._board_occupancy(best_board)
            return best_board.fen(), best_move.uci()

        if prev_sim >= 116:
            return prev_fen, ""

        # Level 4: Opposite-turn recovery
        if visual_occupancy is not None:
            b_alt = b_prev.copy()
            b_alt.turn = not b_prev.turn
            b_alt.ep_square = None
            best_alt_board, best_alt_move, best_alt_score = None, None, -1
            for move in b_alt.legal_moves:
                b_test = b_alt.copy()
                b_test.push(move)
                score = sum(1 for sq in chess.SQUARES if (b_test.piece_at(sq) is not None) == visual_occupancy[sq])
                if score > best_alt_score:
                    best_alt_score, best_alt_board, best_alt_move = score, b_test, move
            if best_alt_board is not None and best_alt_score >= 62:
                if logger:
                    logger.warn(f"[Vision Recovery] Opposite-turn move '{best_alt_move.uci()}' ({best_alt_score}/64)")
                self.confirmed_occupancy = self._board_occupancy(best_alt_board)
                return best_alt_board.fen(), best_alt_move.uci()

        return prev_fen, ""
