#!/usr/bin/env python3
"""
Nodo ROS 2 per il motore scacchistico Stockfish 16.

Funzionalità:
1. Sottoscrive il topic `/chessboard/detected_fen` prodotto dal nodo di visione.
2. Fornisce il servizio `/stockfish/compute_best_move` (std_srvs/srv/Trigger) e il topic `/stockfish/human_turn_done`:
   - Normalizza la posizione FEN rilevata per il turno del robot (`robot_color`);
   - Calcola la migliore contromossa tramite Stockfish 16 con `UCI_LimitStrength` e `UCI_Elo` (1320-3190);
   - Pubblica la mossa UCI su `/stockfish/best_move` e la restituisce nella risposta del servizio.
"""

import os
import shutil
import threading
from typing import Tuple

import chess
import chess.engine
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger


def find_stockfish_binary() -> str:
    """Individua l'eseguibile di Stockfish nel sistema o nel container."""
    candidates = [
        "/usr/local/bin/stockfish",
        "/usr/games/stockfish",
        "/usr/bin/stockfish",
        shutil.which("stockfish"),
    ]
    for c in candidates:
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    return "stockfish"


def normalize_fen_for_turn(fen: str, target_turn: chess.Color) -> chess.Board:
    """Parse a FEN string for target_turn, preserving valid castling rights per side and clearing ep_square on flip."""
    raw = (fen or "").strip() or chess.STARTING_FEN
    parts = raw.split()
    turn_char = "b" if target_turn == chess.BLACK else "w"
    if len(parts) == 1:
        raw = f"{parts[0]} {turn_char} KQkq - 0 1"

    try:
        board = chess.Board(raw)
    except Exception:
        board = chess.Board(f"{parts[0]} {turn_char} - - 0 1")

    if board.turn != target_turn:
        board.turn = target_turn
        board.ep_square = None

    board.castling_rights = board.clean_castling_rights()
    if not board.is_valid():
        board = chess.Board(f"{parts[0]} {turn_char} - - 0 1")
        if not board.is_valid():
            raise ValueError(f"FEN non valido per Stockfish: {fen}")
    return board


class StockfishNode(Node):
    def __init__(self):
        super().__init__("stockfish_node")
        self.get_logger().info("🧠 Inizializzazione nodo Stockfish 16 Engine...")

        self.declare_parameter("stockfish_path", find_stockfish_binary())
        self.declare_parameter("elo", 2000)
        self.declare_parameter("move_time_sec", 1.0)
        self.declare_parameter("robot_color", "black")

        self.stockfish_path = self.get_parameter("stockfish_path").get_parameter_value().string_value
        raw_elo = self.get_parameter("elo").get_parameter_value().integer_value
        self.elo = max(1320, min(3190, raw_elo))
        if raw_elo != self.elo:
            self.get_logger().warn(
                f"⚠️ Elo richiesto ({raw_elo}) fuori range Stockfish [1320..3190], impostato a {self.elo}."
            )
        self.move_time = self.get_parameter("move_time_sec").get_parameter_value().double_value
        self.robot_color = self.get_parameter("robot_color").get_parameter_value().string_value

        self.get_logger().info(
            f"♟️ Eseguibile Stockfish: {self.stockfish_path} (Elo: {self.elo}, Robot Color: {self.robot_color})"
        )

        self._engine_lock = threading.Lock()
        self.engine = None
        self.init_engine()

        self.latest_fen = chess.STARTING_FEN

        self.fen_sub = self.create_subscription(String, "/chessboard/detected_fen", self.fen_callback, 10)
        self.best_move_pub = self.create_publisher(String, "/stockfish/best_move", 10)
        self.srv = self.create_service(Trigger, "/stockfish/compute_best_move", self.handle_compute_best_move)
        self.trigger_sub = self.create_subscription(Empty, "/stockfish/human_turn_done", self.handle_trigger_topic, 10)

        self.get_logger().info("✅ Nodo Stockfish 16 attivo e pronto su /stockfish/compute_best_move!")

    def init_engine(self) -> None:
        try:
            engine = chess.engine.SimpleEngine.popen_uci(self.stockfish_path)
            engine.configure({"UCI_LimitStrength": True, "UCI_Elo": self.elo})
            self.engine = engine
            self.get_logger().info(
                f"🚀 Motore Stockfish 16 connesso con successo! (UCI_LimitStrength=True, UCI_Elo={self.elo})"
            )
        except Exception as e:
            self.engine = None
            self.get_logger().error(f"Errore avvio motore Stockfish ({self.stockfish_path}): {e}")

    def fen_callback(self, msg: String) -> None:
        fen_candidate = msg.data.strip()
        if not fen_candidate:
            return
        parts = fen_candidate.split()
        if len(parts) == 1:
            turn_char = "w" if self.robot_color.lower().startswith("w") else "b"
            fen_candidate = f"{parts[0]} {turn_char} KQkq - 0 1"
        self.latest_fen = fen_candidate
        self.get_logger().info(f"📥 Ricevuto FEN aggiornato da visione: {self.latest_fen}")

    def handle_trigger_topic(self, _msg: Empty) -> None:
        self.calculate_and_publish_best_move()

    def handle_compute_best_move(self, _request, response):
        success, best_move, info = self.calculate_and_publish_best_move()
        response.success = success
        response.message = best_move if (success and best_move) else info
        return response

    def calculate_and_publish_best_move(self) -> Tuple[bool, str, str]:
        """Calcola con Stockfish la mossa migliore per il colore del robot."""
        is_black = not self.robot_color.lower().startswith("w")
        target_turn = chess.BLACK if is_black else chess.WHITE

        try:
            board = normalize_fen_for_turn(self.latest_fen, target_turn)
        except Exception as e:
            err = f"FEN non valido per Stockfish ({self.latest_fen}): {e}"
            self.get_logger().error(err)
            return False, "", err

        color_str = "NERO (Black)" if is_black else "BIANCO (White)"
        self.get_logger().info(f"🤔 Stockfish sta calcolando la mossa migliore per il {color_str}...")
        self.get_logger().info(f"   FEN attivo per Stockfish: {board.fen()}")

        if board.is_checkmate():
            msg = "🏆 Scaccomatto! Partita conclusa."
            self.get_logger().info(msg)
            return True, "", msg
        if board.is_stalemate() or board.is_insufficient_material():
            msg = "🤝 Patta! Partita conclusa."
            self.get_logger().info(msg)
            return True, "", msg

        with self._engine_lock:
            if self.engine is None:
                self.init_engine()
                if self.engine is None:
                    return False, "", "Motore Stockfish non disponibile!"

            try:
                result = self.engine.play(board, chess.engine.Limit(time=self.move_time))
                if not result or not result.move:
                    return False, "", "Nessuna mossa generata da Stockfish!"

                best_move_uci = result.move.uci()
                self.get_logger().info(f"💡 Best Move Stockfish: {best_move_uci.upper()}")
                self.best_move_pub.publish(String(data=best_move_uci))
                return True, best_move_uci, f"Best move calcolata: {best_move_uci}"
            except Exception as e:
                err = f"Errore durante l'elaborazione Stockfish: {e}"
                self.get_logger().error(err)
                try:
                    self.engine.quit()
                except Exception:
                    pass
                self.engine = None
                return False, "", err

    def destroy_node(self) -> None:
        with self._engine_lock:
            if self.engine is not None:
                try:
                    self.engine.quit()
                except Exception:
                    pass
                self.engine = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StockfishNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
