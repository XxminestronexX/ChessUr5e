#!/usr/bin/env python3
"""
Script per ruotare o spostare la scacchiera in Gazebo durante il gioco.
Dimostra che il sistema calcola la posa di scatto e le mosse
in modo rigidamente ancorato al marker ArUco.
"""

import json
import math
import sys
from typing import Optional

import chess
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose

from robot_arms.board_geometry import (
    ARUCO_LOCAL_X,
    ARUCO_LOCAL_Y,
    ARUCO_LOCAL_Z,
    board_to_gazebo_names,
    get_chessboard_gazebo_pose,
    resolve_pose_json_path,
    square_pose_from_board_center,
)


class ChessboardRotator(Node):
    def __init__(self):
        super().__init__("chessboard_rotator")
        self.set_pose_client = self.create_client(SetEntityPose, "/world/empty/set_pose")

        self.get_logger().info("⏳ Connessione al servizio Gazebo /world/empty/set_pose...")
        self.service_available = self.set_pose_client.wait_for_service(timeout_sec=5.0)
        if not self.service_available:
            self.get_logger().error("❌ Servizio /world/empty/set_pose non disponibile dopo 5.0s!")

    def set_model_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> bool:
        if not self.service_available:
            self.get_logger().error(f"Servizio set_pose non pronto; impossibile spostare '{name}'.")
            return False
        req = SetEntityPose.Request()
        req.entity.name = name
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.z = math.sin(yaw / 2.0)
        req.pose.orientation.w = math.cos(yaw / 2.0)

        fut = self.set_pose_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
        if not fut.done():
            self.get_logger().warn(f"⏱️ Timeout impostando posa per '{name}'.")
            return False
        try:
            res = fut.result()
        except Exception as e:
            self.get_logger().warn(f"Errore chiamata set_pose per '{name}': {e}")
            return False
        if res is None or not getattr(res, "success", True):
            self.get_logger().warn(f"⚠️ set_pose ha restituito fallimento per '{name}'.")
            return False
        return True

    def get_latest_fen_or_board(self) -> Optional[str]:
        """Recupera l'ultimo FEN noto dal file pose JSON risolto dinamicamente."""
        try:
            with open(resolve_pose_json_path(), "r") as f:
                data = json.load(f)
                return data.get("latest_fen")
        except Exception:
            return None

    def rotate_board_and_pieces(
        self,
        delta_degrees: float,
        board_state: Optional[dict] = None,
        game_board: Optional[chess.Board] = None,
    ) -> None:
        pose = get_chessboard_gazebo_pose()
        if not pose or len(pose) < 4 or not all(math.isfinite(v) for v in pose):
            self.get_logger().error("❌ Posa della scacchiera da Gazebo non valida.")
            return

        cx, cy, cz, current_yaw = pose
        new_yaw = current_yaw + math.radians(delta_degrees)

        print("\n" + "=" * 65)
        print(f"🔄 ROTAZIONE SCACCHIERA IN CORSO: {delta_degrees:+.1f}°")
        print("=" * 65)
        print(f"📍 Centro scacchiera: ({cx:.4f}, {cy:.4f}, {cz:.4f})")
        print(f"🧭 Yaw precedente:   {math.degrees(current_yaw):.1f}° ({current_yaw:.4f} rad)")
        print(f"🧭 Nuovo Yaw:         {math.degrees(new_yaw):.1f}° ({new_yaw:.4f} rad)")

        if not self.set_model_pose("chessboard", cx, cy, cz, new_yaw):
            return
        print("✅ Scacchiera ruotata in Gazebo.")

        pieces_to_move = []
        if board_state:
            for sq, (piece_name, _ptype, is_black) in board_state.items():
                col = ord(sq[0]) - ord("a")
                row = int(sq[1]) - 1
                pieces_to_move.append((piece_name, row, col, is_black))
        else:
            board = game_board
            if board is None:
                latest_fen = self.get_latest_fen_or_board()
                if latest_fen:
                    try:
                        board = chess.Board(latest_fen)
                    except Exception:
                        board = None
            if board is None:
                board = chess.Board()
            for name, (row, col, is_black) in board_to_gazebo_names(board).items():
                pieces_to_move.append((name, row, col, is_black))

        moved = 0
        for name, row, col, is_black in pieces_to_move:
            gx, gy, gz, p_yaw = square_pose_from_board_center(cx, cy, cz, new_yaw, row, col, is_black)
            if self.set_model_pose(name, gx, gy, gz, p_yaw):
                moved += 1

        print(f"✅ {moved}/{len(pieces_to_move)} pezzi riposizionati solidalmente con la scacchiera.")

        ax = cx + ARUCO_LOCAL_X * math.cos(new_yaw) - ARUCO_LOCAL_Y * math.sin(new_yaw)
        ay = cy + ARUCO_LOCAL_X * math.sin(new_yaw) + ARUCO_LOCAL_Y * math.cos(new_yaw)
        az = cz + ARUCO_LOCAL_Z

        print("-" * 65)
        print("🎯 STATO FISICO GAZEBO AGGIORNATO (All'insaputa del robot):")
        print(f"  • Nuova posizione fisica ArUco:      X={ax:.4f}, Y={ay:.4f}, Z={az:.4f}, Yaw={math.degrees(new_yaw):.1f}°")
        print("=" * 65)


def main():
    rclpy.init()
    rotator = ChessboardRotator()
    try:
        if len(sys.argv) > 1:
            try:
                delta_deg = float(sys.argv[1])
            except ValueError:
                print(f"Angolo '{sys.argv[1]}' non valido. Usa un valore numerico come 25 o -30.")
                return
        else:
            print("\n" + "=" * 65)
            print("♟️  TEST ROTAZIONE SCACCHIERA IN TEMPO REALE DURANTE IL GIOCO  ♟️")
            print("=" * 65)
            try:
                val = input("👉 Inserisci l'angolo di rotazione in gradi (es. 25, -45, 90): ").strip()
                delta_deg = float(val) if val else 25.0
            except (ValueError, EOFError):
                delta_deg = 25.0

        rotator.rotate_board_and_pieces(delta_deg)
    finally:
        rotator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
