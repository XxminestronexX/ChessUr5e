#!/usr/bin/env python3
"""
Nodo ROS 2 per la telecamera Intel RealSense D435 in Gazebo Sim
e riconoscimento automatico della scacchiera tramite ChessQueries (ViT-L/14 + DETR Decoder).
"""

import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

import chess
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
import scipy.spatial.transform as st
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from robot_arms.board_geometry import (
    ARUCO_LOCAL_X,
    ARUCO_LOCAL_Y,
    ARUCO_LOCAL_Z,
    resolve_pose_json_path,
)
from robot_arms.vision_utils import (
    FenReconciler,
    detect_aruco_markers,
    estimate_single_marker_pose,
    extract_visual_occupancy,
    make_camera_matrix,
    rectify_board_image,
    ros_image_to_cv2,
)

WORKSPACE_DIR = Path("/workspace/ChessUr5e") if Path("/workspace/ChessUr5e").exists() else Path.cwd()
if str(WORKSPACE_DIR) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_DIR))

try:
    from chessqueries.models.predictor import Predictor
    CHESSQUERIES_AVAILABLE = True
    CHESSQUERIES_IMPORT_ERROR = ""
except ImportError as e:
    CHESSQUERIES_AVAILABLE = False
    CHESSQUERIES_IMPORT_ERROR = str(e)


class CameraBoardRecognitionNode(Node):
    def __init__(self):
        super().__init__(
            "camera_board_recognition_node",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)],
        )
        self.get_logger().info("📷 Inizializzazione nodo Camera D435 + ChessQueries Recognition...")

        self.cb_group = ReentrantCallbackGroup()
        self.workspace_dir = WORKSPACE_DIR
        self.images_dir = self.workspace_dir / "images"
        self.images_dir.mkdir(parents=True, exist_ok=True)

        self.ckpt_path = (
            self.workspace_dir / "checkpoints" / "release" / "chessqueries-vitl-644-safetensors-fp16-r1.safetensors"
        )
        self.snapshot_path = self.images_dir / "latest_chessboard_snapshot.jpg"
        self.annotated_path = self.images_dir / "latest_recognition_viz.jpg"
        self.crop_path = self.images_dir / "latest_chessboard_crop.jpg"
        self.detected_pose_file = Path(resolve_pose_json_path())
        self.frame_counter = 0

        # ArUco (DICT_4X4_50, Marker ID 0)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = (
            cv2.aruco.DetectorParameters()
            if hasattr(cv2.aruco, "DetectorParameters")
            else cv2.aruco.DetectorParameters_create()
        )
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_detector = (
            cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            if hasattr(cv2.aruco, "ArucoDetector")
            else None
        )
        self.marker_size = 0.05
        self.camera_hfov = 1.45
        self.detected_aruco_data: Optional[dict] = None

        # TF2 & Publishers
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.aruco_pose_pub = self.create_publisher(PoseStamped, "/chessboard/aruco_pose", 10)
        self.board_pose_pub = self.create_publisher(PoseStamped, "/chessboard/detected_pose", 10)
        self.fen_pub = self.create_publisher(String, "/chessboard/detected_fen", 10)
        self.move_pub = self.create_publisher(String, "/chessboard/detected_move", 10)

        # ChessQueries Predictor
        self.predictor = None
        if CHESSQUERIES_AVAILABLE and self.ckpt_path.exists():
            self.get_logger().info(f"🧠 Caricamento pesi modello ChessQueries da: {self.ckpt_path}...")
            try:
                self.predictor = Predictor.from_checkpoint(str(self.ckpt_path), resolution=644, device="cpu")
                self.get_logger().info("✅ Modello ChessQueries (ViT-L/14) caricato con successo!")
            except Exception as e:
                self.get_logger().error(f"Errore nel caricamento dei pesi ChessQueries: {e}")
        else:
            if not CHESSQUERIES_AVAILABLE:
                self.get_logger().warn(f"⚠️ Modulo chessqueries non disponibile: {CHESSQUERIES_IMPORT_ERROR}")
            if not self.ckpt_path.exists():
                self.get_logger().warn(f"⚠️ Checkpoint {self.ckpt_path} non trovato!")

        # Image & GUI state
        self._img_lock = threading.Lock()
        self.latest_cv_image: Optional[np.ndarray] = None
        self.latest_image_time = 0.0
        self.annotated_display_image: Optional[np.ndarray] = None
        self.annotated_display_until = 0.0

        # Game/FEN state
        self.reconciler = FenReconciler()
        self.last_detected_move = ""
        self.canonical_fen: Optional[str] = None
        self.previous_fen = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
        if self.detected_pose_file.exists():
            try:
                with open(self.detected_pose_file, "r") as f:
                    saved = json.load(f)
                    if saved.get("latest_fen"):
                        self.previous_fen = saved["latest_fen"]
            except Exception:
                pass

        # Subscriptions & Services (ReentrantCallbackGroup avoids service/image deadlock)
        self.img_sub = self.create_subscription(
            Image, "/camera/image_raw", self.image_callback, 10, callback_group=self.cb_group
        )
        self.trigger_sub = self.create_subscription(
            Empty, "/chessboard_camera/trigger", self.handle_snapshot_topic, 10, callback_group=self.cb_group
        )
        self.game_turn_sub = self.create_subscription(
            String, "/chessboard/canonical_fen", self.game_turn_callback, 10, callback_group=self.cb_group
        )
        self.srv = self.create_service(
            Trigger,
            "/chessboard_camera/snapshot_and_recognize",
            self.handle_snapshot_service,
            callback_group=self.cb_group,
        )
        self.aruco_only_srv = self.create_service(
            Trigger,
            "/chessboard_camera/detect_aruco_only",
            self.handle_aruco_only_service,
            callback_group=self.cb_group,
        )

        self.window_name = "Intel RealSense D435 - Chessboard Recognition (Gazebo Sim)"
        self.gui_enabled = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        self.get_logger().info("🚀 Nodo Camera D435 operativo! In ascolto su /camera/image_raw")

    def _save_images(self, img: np.ndarray, *paths: Path) -> None:
        for path in paths:
            cv2.imwrite(str(path), img)

    def _write_pose_json(self) -> None:
        if self.detected_aruco_data is None:
            return
        try:
            with open(self.detected_pose_file, "w") as f:
                json.dump(self.detected_aruco_data, f, indent=2)
        except Exception as e:
            self.get_logger().error(f"Errore scrittura {self.detected_pose_file}: {e}")

    def _acquire_frame(self, timeout_sec: float = 3.0) -> Optional[np.ndarray]:
        t0 = time.monotonic()
        while (time.monotonic() - t0) < timeout_sec:
            with self._img_lock:
                if self.latest_cv_image is not None:
                    break
            time.sleep(0.05)

        with self._img_lock:
            if self.latest_cv_image is None:
                return None
            age = time.monotonic() - self.latest_image_time
            prev_time = self.latest_image_time
            img = self.latest_cv_image.copy()

        if age > 3.0:
            self.get_logger().warn(f"⚠️ Fotogramma telecamera obsoleto ({age:.1f}s > 3.0s), attendo aggiornamento...")
            t_wait = time.monotonic()
            while (time.monotonic() - t_wait) < 1.5:
                with self._img_lock:
                    if self.latest_image_time > prev_time and self.latest_cv_image is not None:
                        return self.latest_cv_image.copy()
                time.sleep(0.05)
        return img

    def game_turn_callback(self, msg: String) -> None:
        try:
            fen_str = msg.data.strip()
            if chess.Board(fen_str).is_valid():
                self.canonical_fen = fen_str
                self.previous_fen = fen_str
                self.reconciler.confirmed_occupancy = None
                self.get_logger().info(f"📜 [Canonical State Updated] FEN Partita ricevuto: {self.canonical_fen}")
        except Exception:
            pass

    def image_callback(self, msg: Image) -> None:
        try:
            frame = ros_image_to_cv2(msg)
            with self._img_lock:
                self.latest_cv_image = frame
                self.latest_image_time = time.monotonic()
        except Exception as e:
            self.get_logger().error(f"Errore decodifica immagine telecamera: {e}")

    def get_display_frame(self) -> Optional[np.ndarray]:
        if self.annotated_display_image is not None and time.monotonic() < self.annotated_display_until:
            return self.annotated_display_image
        with self._img_lock:
            return None if self.latest_cv_image is None else self.latest_cv_image.copy()

    def handle_snapshot_topic(self, _msg: Empty) -> None:
        self.run_recognition()

    def handle_aruco_only_service(self, _request, response):
        img = self._acquire_frame(timeout_sec=2.0)
        if img is None:
            response.success = False
            response.message = "Nessun fotogramma ricevuto dalla telecamera!"
            return response
        annotated = img.copy()
        h, w = annotated.shape[:2]
        detected = self.detect_and_process_aruco(annotated, w, h) is not None
        response.success = detected
        response.message = (
            "Marker ArUco rilevato con successo"
            if detected
            else "Marker ArUco non trovato nel fotogramma corrente"
        )
        return response

    def handle_snapshot_service(self, _request, response):
        success, _msg, fen, det_move = self.run_recognition()
        response.success = success
        response.message = f"{det_move}|{fen}"
        return response

    def run_recognition(self) -> Tuple[bool, str, str, str]:
        """Cattura fotogramma, rileva ArUco, esegue ChessQueries + FenReconciler e pubblica risultati."""
        self.get_logger().info("📸 [D435 Camera] Acquisizione fotogramma dalla scacchiera...")
        img = self._acquire_frame(timeout_sec=3.0)
        if img is None:
            err_msg = "Nessun fotogramma ricevuto dalla telecamera /camera/image_raw!"
            self.get_logger().error(err_msg)
            return False, err_msg, "", ""

        self.frame_counter += 1
        ts_str = time.strftime("%Y%m%d_%H%M%S")
        self._save_images(
            img,
            self.snapshot_path,
            self.workspace_dir / "latest_chessboard_snapshot.jpg",
            self.images_dir / f"snapshot_{ts_str}_{self.frame_counter}.jpg",
        )
        self.get_logger().info(f"💾 Snapshot telecamera salvato in: {self.snapshot_path}")

        annotated = img.copy()
        h, w = annotated.shape[:2]
        aruco_pose = self.detect_and_process_aruco(annotated, w, h)

        detected_fen = "8/8/8/8/8/8/8/8 w - - 0 1"
        visual_occupancy = None
        if self.predictor is not None:
            try:
                inference_img_path = str(self.snapshot_path)
                if aruco_pose is not None:
                    rvec, tvec, K, dist = aruco_pose
                    rect_img = rectify_board_image(img, rvec, tvec, K, dist, crop_path=str(self.crop_path))
                    if rect_img is not None:
                        self._save_images(rect_img, self.workspace_dir / "latest_chessboard_crop.jpg")
                        inference_img_path = str(self.crop_path)
                        visual_occupancy = extract_visual_occupancy(rect_img)

                self.get_logger().info("🔍 Esecuzione inferenza ChessQueries (ViT-L + DETR)...")
                preds = self.predictor.predict([inference_img_path])
                if preds:
                    detected_fen = preds[0].fen
                    self.get_logger().info(f"♟️ FEN Riconosciuto da Camera: {detected_fen}")
            except Exception as e:
                self.get_logger().error(f"Errore durante l'inferenza di ChessQueries: {e}")
        else:
            self.get_logger().warn("⚠️ Modello ChessQueries non caricato. Generazione preview immagine.")

        final_fen, detected_move = self.reconciler.reconcile(
            self.previous_fen, detected_fen, visual_occupancy, logger=self.get_logger()
        )
        if self.canonical_fen:
            try:
                if chess.Board(self.canonical_fen).fen().split()[0] == final_fen.split()[0]:
                    final_fen = self.canonical_fen
            except Exception:
                pass

        self.previous_fen = final_fen
        self.last_detected_move = detected_move or ""

        if self.detected_aruco_data is not None:
            self.detected_aruco_data["latest_fen"] = final_fen
            self.detected_aruco_data["last_detected_move"] = self.last_detected_move
            self._write_pose_json()

        # Overlay annotato e preservazione temporanea nella GUI
        overlay = annotated.copy()
        cv2.rectangle(overlay, (0, 0), (w, 65), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.7, annotated, 0.3, 0, annotated)
        cv2.putText(annotated, "Intel RealSense D435 - Chessboard View", (15, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(annotated, f"FEN: {final_fen[:40]}...", (15, 52),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        self._save_images(annotated, self.annotated_path, self.workspace_dir / "latest_recognition_viz.jpg")
        self.annotated_display_image = annotated.copy()
        self.annotated_display_until = time.monotonic() + 5.0

        self.fen_pub.publish(String(data=final_fen))
        self.move_pub.publish(String(data=self.last_detected_move))
        self.print_ascii_board(final_fen)

        return True, "Riconoscimento scacchiera completato", final_fen, self.last_detected_move

    def detect_and_process_aruco(
        self, annotated_img: np.ndarray, w: int, h: int
    ) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
        """Rileva marker ArUco ID 0, pubblica pose TF2->world, aggiorna JSON e ritorna (rvec, tvec, K, dist)."""
        corners, ids, _ = detect_aruco_markers(annotated_img, self.aruco_detector, self.aruco_dict, self.aruco_params)
        if ids is None or 0 not in ids:
            self.get_logger().warn("⚠️ [Visione ArUco] Marker ID 0 non rilevato nel fotogramma.")
            if self.detected_aruco_data is not None:
                self.detected_aruco_data["detected"] = False
                self._write_pose_json()
            return None

        idx = list(ids.flatten()).index(0)
        K, dist = make_camera_matrix(w, h, self.camera_hfov)
        rvec, tvec = estimate_single_marker_pose(corners[idx], K, dist, self.marker_size)
        rvec_1d, tvec_1d = rvec.reshape(3), tvec.reshape(3)

        cv2.aruco.drawDetectedMarkers(annotated_img, corners, ids)
        cv2.drawFrameAxes(annotated_img, K, dist, rvec_1d, tvec_1d, 0.05, 2)

        R_cv, _ = cv2.Rodrigues(rvec_1d)
        try:
            t = self.tf_buffer.lookup_transform("world", "hande_camera_link", rclpy.time.Time())
            t_link = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
            q_link = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
        except Exception as e:
            self.get_logger().warn(f"TF lookup 'world'->'hande_camera_link' non pronto ({e}), uso fallback cinematico.")
            t_link = np.array([-0.9042, -0.2239, 0.6678])
            q_link = [0.7068, 0.7074, 0.0, 0.0]

        R_link = st.Rotation.from_quat(q_link).as_matrix()
        R_sensor_in_link = st.Rotation.from_euler("xyz", [-1.57079633, -1.57079633, 0.0]).as_matrix()
        R_opt_from_gz = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])

        R_opt_world = R_link @ R_sensor_in_link @ R_opt_from_gz
        aruco_pos_world = t_link + R_opt_world @ tvec_1d
        R_marker_world = R_opt_world @ R_cv

        marker_y = R_marker_world[:, 1]
        board_yaw = math.atan2(marker_y[1], marker_y[0])
        ax, ay, az = float(aruco_pos_world[0]), float(aruco_pos_world[1]), float(aruco_pos_world[2])
        bx = ax - (ARUCO_LOCAL_X * math.cos(board_yaw) - ARUCO_LOCAL_Y * math.sin(board_yaw))
        by = ay - (ARUCO_LOCAL_X * math.sin(board_yaw) + ARUCO_LOCAL_Y * math.cos(board_yaw))
        bz = az - ARUCO_LOCAL_Z

        self.detected_aruco_data = {
            "aruco": {"x": ax, "y": ay, "z": az, "yaw": board_yaw},
            "chessboard": {"x": bx, "y": by, "z": bz, "yaw": board_yaw},
            "latest_fen": self.previous_fen,
            "detected": True,
            "timestamp": time.time(),
        }
        self._write_pose_json()

        stamp = self.get_clock().now().to_msg()
        for pub, (px, py, pz) in ((self.aruco_pose_pub, (ax, ay, az)), (self.board_pose_pub, (bx, by, bz))):
            msg = PoseStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = "world"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = px, py, pz
            msg.pose.orientation.z = math.sin(board_yaw / 2.0)
            msg.pose.orientation.w = math.cos(board_yaw / 2.0)
            pub.publish(msg)

        self.get_logger().info(
            f"🎯 [Visione ArUco D435] Marker #0 RILEVATO: ({ax:.3f}, {ay:.3f}, {az:.3f}) | "
            f"Scacchiera stimata: ({bx:.3f}, {by:.3f}) Yaw={math.degrees(board_yaw):.1f}°"
        )
        cv2.putText(
            annotated_img,
            f"ArUco #0 RILEVATO: ({ax:.2f}, {ay:.2f}) Yaw: {math.degrees(board_yaw):.1f}deg",
            (15, h - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0),
            2,
        )
        return rvec, tvec, K, dist

    def print_ascii_board(self, fen: str) -> None:
        """Stampa la griglia 8x8 a terminale a partire dal FEN."""
        rows = fen.split()[0].split("/")
        print("\n" + "=" * 55)
        print("📷  STATO SCACCHIERA ACQUISITO DALLA TELECAMERA D435  📷")
        print("=" * 55)
        print("    a   b   c   d   e   f   g   h")
        print("  +---+---+---+---+---+---+---+---+")
        for idx, row in enumerate(rows):
            rank = 8 - idx
            cells = "".join(" . |" * int(c) if c.isdigit() else f" {c} |" for c in row)
            print(f"{rank} |{cells} {rank}")
            print("  +---+---+---+---+---+---+---+---+")
        print("    a   b   c   d   e   f   g   h")
        print(f"👉 FEN: {fen}")
        print("=" * 55 + "\n")


def main(args=None):
    rclpy.init(args=args)
    node = CameraBoardRecognitionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    window_created = False
    try:
        while rclpy.ok() and spin_thread.is_alive():
            if node.gui_enabled:
                try:
                    if not window_created:
                        cv2.namedWindow(node.window_name, cv2.WINDOW_NORMAL)
                        cv2.resizeWindow(node.window_name, 800, 600)
                        window_created = True
                    frame = node.get_display_frame()
                    if frame is not None:
                        cv2.imshow(node.window_name, frame)
                    cv2.waitKey(30)
                except Exception as e:
                    node.get_logger().warn(f"Visualizzazione GUI disabilitata: {e}")
                    node.gui_enabled = False
                    time.sleep(0.05)
            else:
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if window_created:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass


if __name__ == "__main__":
    main()
