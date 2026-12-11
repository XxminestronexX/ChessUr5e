#!/usr/bin/env python3
"""
Calibrazione automatica Eye-in-Hand (parametri estrinseci camera -> polso robot).

Calcola la trasformata rigida T_ee_cam tra il frame del robot (`tool0` o `hande_base_link`)
e il frame ottico della telecamera (`camera_color_optical_frame`) usando un marker
ArUco ID 0 (DICT_4X4_50) fermo sul tavolo.

Modalità supportate:
  1) Guidata (default): sposti il robot (es. in Freedrive) in 15-20 pose diverse e premi [INVIO]
  2) Automatica (--auto): muove il polso via MoveIt 2 su una serie di pose predefinite
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import scipy.spatial.transform as st
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


def ros_image_to_bgr(msg: Image) -> np.ndarray:
    img = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc == 'bgr8':
        return img.reshape((msg.height, msg.width, 3))
    if enc == 'rgb8':
        return cv2.cvtColor(img.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
    if enc in ('mono8', '8uc1'):
        return cv2.cvtColor(img.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
    return img.reshape((msg.height, msg.width, -1))


def make_transform(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def evaluate_consistency_mm(
    T_world_ee_list: list[np.ndarray],
    T_cam_marker_list: list[np.ndarray],
    R_ee_cam: np.ndarray,
    t_ee_cam: np.ndarray,
) -> float:
    """Calcola la deviazione standard (in mm) della posa stimata del marker nel mondo."""
    T_ee_cam = make_transform(R_ee_cam, t_ee_cam)
    positions = []
    for T_we, T_cm in zip(T_world_ee_list, T_cam_marker_list):
        T_wm = T_we @ T_ee_cam @ T_cm
        positions.append(T_wm[:3, 3])
    pts = np.array(positions)
    centroid = pts.mean(axis=0)
    dists_mm = np.linalg.norm(pts - centroid, axis=1) * 1000.0
    return float(np.sqrt(np.mean(dists_mm ** 2)))


def solve_handeye_best(
    T_world_ee_list: list[np.ndarray],
    T_cam_marker_list: list[np.ndarray],
) -> tuple[str, np.ndarray, np.ndarray, dict[str, float]]:
    """Confronta i metodi TSAI, PARK e HORAUD e sceglie quello con minor residuo 3D."""
    R_g2b = [T[:3, :3] for T in T_world_ee_list]
    t_g2b = [T[:3, 3].reshape(3, 1) for T in T_world_ee_list]
    R_t2c = [T[:3, :3] for T in T_cam_marker_list]
    t_t2c = [T[:3, 3].reshape(3, 1) for T in T_cam_marker_list]

    methods = {
        'TSAI': cv2.CALIB_HAND_EYE_TSAI,
        'PARK': cv2.CALIB_HAND_EYE_PARK,
        'HORAUD': cv2.CALIB_HAND_EYE_HORAUD,
    }

    results = {}
    errors_mm = {}
    for name, flag in methods.items():
        try:
            R_c2g, t_c2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=flag)
            err = evaluate_consistency_mm(T_world_ee_list, T_cam_marker_list, R_c2g, t_c2g)
            results[name] = (R_c2g, t_c2g.reshape(3))
            errors_mm[name] = err
        except Exception:
            errors_mm[name] = float('inf')

    best_name = min(errors_mm, key=errors_mm.get)
    best_R, best_t = results[best_name]
    return best_name, best_R, best_t, errors_mm


class HandEyeCalibratorNode(Node):
    def __init__(self, args):
        super().__init__(
            'camera_handeye_calibrator',
            parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.sim)],
        )
        self.args = args
        self.latest_img = None
        self.camera_K = None
        self.camera_dist = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            self.aruco_params = cv2.aruco.DetectorParameters()
        else:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_detector = (
            cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
            if hasattr(cv2.aruco, 'ArucoDetector')
            else None
        )

        self.create_subscription(Image, args.image_topic, self._img_cb, 10)
        if args.camera_info_topic:
            self.create_subscription(CameraInfo, args.camera_info_topic, self._info_cb, 10)

        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]
        self.current_q = None
        if args.auto:
            from sensor_msgs.msg import JointState
            from moveit_msgs.action import MoveGroup
            self.create_subscription(JointState, '/joint_states', self._js_cb, 10)
            self.move_group_client = ActionClient(self, MoveGroup, '/move_action')

    def _img_cb(self, msg: Image):
        self.latest_img = ros_image_to_bgr(msg)

    def _info_cb(self, msg: CameraInfo):
        if len(msg.k) == 9 and msg.k[0] > 0.0:
            self.camera_K = np.array(msg.k, dtype=np.float32).reshape((3, 3))
            self.camera_dist = (
                np.array(msg.d, dtype=np.float32) if len(msg.d) > 0 else np.zeros(5, dtype=np.float32)
            )

    def _js_cb(self, msg):
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in self.joint_names):
            self.current_q = [name_to_pos[j] for j in self.joint_names]

    def _get_intrinsics(self, w: int, h: int) -> tuple[np.ndarray, np.ndarray]:
        if self.camera_K is not None:
            return self.camera_K, (self.camera_dist if self.camera_dist is not None else np.zeros(5, dtype=np.float32))
        fx = (w / 2.0) / math.tan(1.45 / 2.0)
        K = np.array([[fx, 0, w / 2.0], [0, fx, h / 2.0], [0, 0, 1]], dtype=np.float32)
        return K, np.zeros(5, dtype=np.float32)

    def detect_marker_pose(self) -> np.ndarray | None:
        if self.latest_img is None:
            return None
        img = self.latest_img
        h, w = img.shape[:2]
        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(img)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(img, self.aruco_dict, parameters=self.aruco_params)
        if ids is None or self.args.marker_id not in ids:
            return None

        idx = list(ids.flatten()).index(self.args.marker_id)
        K, dist = self._get_intrinsics(w, h)
        half = self.args.marker_size / 2.0
        obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)
        img_pts = corners[idx].reshape(-1, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        R_cm, _ = cv2.Rodrigues(rvec)
        return make_transform(R_cm, tvec.reshape(3))

    def lookup_ee_pose(self) -> np.ndarray | None:
        try:
            t = self.tf_buffer.lookup_transform(self.args.world_frame, self.args.ee_frame, rclpy.time.Time())
            tr = t.transform.translation
            rot = t.transform.rotation
            R = st.Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]).as_matrix()
            return make_transform(R, [tr.x, tr.y, tr.z])
        except Exception:
            return None

    def move_to_joints(self, q_target: list[float]) -> bool:
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.msg import Constraints, JointConstraint
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("MoveGroup /move_action non disponibile.")
            return False
        goal = MoveGroup.Goal()
        goal.request.group_name = 'ur_manipulator'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 2.0
        goal.request.max_velocity_scaling_factor = 0.25
        goal.request.max_acceleration_scaling_factor = 0.25
        c = Constraints()
        for name, val in zip(self.joint_names, q_target):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints.append(c)
        fut = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        gh = fut.result() if fut.done() else None
        if not gh or not gh.accepted:
            return False
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=15.0)
        return True

    def wait_initial_streams(self):
        self.get_logger().info(f"⏳ Attesa stream {self.args.image_topic} e TF {self.args.world_frame}->{self.args.ee_frame}...")
        t0 = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_img is not None and self.lookup_ee_pose() is not None:
                if not self.args.auto or self.current_q is not None:
                    break
            if time.monotonic() - t0 > 20.0:
                self.get_logger().warn("⚠️ Timeout attesa stream/TF iniziali, procedo comunque.")
                break


def main():
    parser = argparse.ArgumentParser(description="Calibrazione automatica estrinseca Eye-in-Hand (ArUco + TF2)")
    parser.add_argument('--sim', action='store_true', help='Usa use_sim_time=True e topic Gazebo (/camera/image_raw)')
    parser.add_argument('--auto', action='store_true', help='Muove automaticamente il polso via MoveIt 2 attorno alla posa corrente')
    parser.add_argument('--samples', type=int, default=16, help='Numero di pose target (default: 16)')
    parser.add_argument('--image-topic', default=None, help='Topic RGB')
    parser.add_argument('--camera-info-topic', default=None, help='Topic CameraInfo')
    parser.add_argument('--world-frame', default='world', help='Frame fisso di riferimento (default: world)')
    parser.add_argument('--ee-frame', default='tool0', help='Frame flangia/polso robot (default: tool0)')
    parser.add_argument('--marker-id', type=int, default=0, help='ID ArUco DICT_4X4_50 (default: 0)')
    parser.add_argument('--marker-size', type=float, default=0.05, help='Lato marker in metri (default: 0.05)')
    parser.add_argument('--output', default='calibrated_camera_extrinsics.yaml', help='File YAML output')
    args = parser.parse_args()

    if args.image_topic is None:
        args.image_topic = '/camera/image_raw' if args.sim else '/camera/camera/color/image_raw'
    if args.camera_info_topic is None:
        args.camera_info_topic = '/camera/camera_info' if args.sim else '/camera/camera/color/camera_info'

    rclpy.init()
    node = HandEyeCalibratorNode(args)
    node.wait_initial_streams()

    T_we_list: list[np.ndarray] = []
    T_cm_list: list[np.ndarray] = []

    try:
        if args.auto:
            base_q = list(node.current_q)
            # Offsets su spalla e polso per introdurre rotazioni su più assi mantenendo il marker in vista
            deltas = [
                (0.00, 0.00, 0.00,  0.00,  0.00,  0.00),
                (0.08, 0.00, 0.00,  0.12,  0.10,  0.20),
                (-0.08, 0.00, 0.00, -0.12, -0.10, -0.20),
                (0.00, 0.06, -0.06, 0.15, -0.12,  0.25),
                (0.00, -0.06, 0.06, -0.15, 0.12, -0.25),
                (0.10, 0.05, -0.05, 0.10,  0.18, -0.15),
                (-0.10, 0.05, -0.05, -0.10, 0.18, 0.15),
                (0.06, -0.05, 0.05, 0.18, -0.15,  0.30),
                (-0.06, -0.05, 0.05, -0.18, -0.15, -0.30),
                (0.12, 0.00, -0.04, 0.00,  0.22,  0.35),
                (-0.12, 0.00, -0.04, 0.00, -0.22, -0.35),
                (0.04, 0.08, -0.08, 0.20,  0.05, -0.25),
                (-0.04, 0.08, -0.08, -0.20, 0.05, 0.25),
                (0.05, -0.04, 0.08, -0.15, 0.20,  0.10),
                (-0.05, -0.04, 0.08, 0.15, -0.20, -0.10),
                (0.00, 0.00, 0.00,  0.00,  0.00,  0.40),
            ]
            for idx, d in enumerate(deltas[:args.samples], 1):
                q = [b + dv for b, dv in zip(base_q, d)]
                print(f"🤖 [{idx}/{min(args.samples, len(deltas))}] Movimento verso posa di calibrazione...")
                if not node.move_to_joints(q):
                    print("   ⚠️ Movimento saltato.")
                    continue
                for _ in range(10):
                    rclpy.spin_once(node, timeout_sec=0.05)
                T_we = node.lookup_ee_pose()
                T_cm = node.detect_marker_pose()
                if T_we is not None and T_cm is not None:
                    T_we_list.append(T_we)
                    T_cm_list.append(T_cm)
                    print(f"   ✅ Campione acquisito ({len(T_we_list)} totali)")
                else:
                    print("   ⚠️ ArUco o TF non rilevato in questa posa, salto.")
            node.move_to_joints(base_q)
        else:
            print("\n" + "=" * 68)
            print("📷 CALIBRAZIONE ESTRINSECA GUIDATA (Eye-in-Hand)")
            print(f"   Frame robot: {args.world_frame} -> {args.ee_frame}")
            print(f"   Topic RGB:   {args.image_topic}")
            print("   Sposta il robot in Freedrive in 15-20 pose diverse (con rotazioni!)")
            print("   Comandi: [INVIO] cattura posa | 'c' calcola ora | 'q' esci")
            print("=" * 68)
            while rclpy.ok() and len(T_we_list) < args.samples:
                for _ in range(5):
                    rclpy.spin_once(node, timeout_sec=0.05)
                T_we = node.lookup_ee_pose()
                T_cm = node.detect_marker_pose()
                status = "ArUco OK ✅" if (T_we is not None and T_cm is not None) else "ArUco/TF non visibile ⚠️"
                cmd = input(f"\n[{len(T_we_list)}/{args.samples}] ({status}) Premi [INVIO] per acquisire: ").strip().lower()
                if cmd == 'q':
                    break
                if cmd == 'c':
                    if len(T_we_list) >= 6:
                        break
                    print("⚠️ Servono almeno 6 campioni prima di calcolare.")
                    continue
                for _ in range(5):
                    rclpy.spin_once(node, timeout_sec=0.05)
                T_we = node.lookup_ee_pose()
                T_cm = node.detect_marker_pose()
                if T_we is not None and T_cm is not None:
                    T_we_list.append(T_we)
                    T_cm_list.append(T_cm)
                    print(f"   ✅ Campione #{len(T_we_list)} salvato!")
                else:
                    print("   ❌ Impossibile acquisire: controlla che ArUco ID 0 e TF siano visibili.")

        if len(T_we_list) < 6:
            print(f"\n❌ Campioni insufficienti ({len(T_we_list)}). Servono almeno 6 pose diverse (consigliate 15+).")
            return

        best_name, R_ec, t_ec, errors = solve_handeye_best(T_we_list, T_cm_list)
        rpy = st.Rotation.from_matrix(R_ec).as_euler('xyz', degrees=False)

        repo_root = Path(__file__).resolve().parents[4]
        out_path = Path(args.output) if os.path.isabs(args.output) else (repo_root / args.output)
        payload = {
            'parent_frame': args.ee_frame,
            'child_frame': 'calibrated_camera_optical_frame',
            'best_method': best_name,
            'consistency_rms_mm': round(errors[best_name], 3),
            'all_methods_rms_mm': {k: round(v, 3) for k, v in errors.items()},
            'samples': len(T_we_list),
            'xyz_m': [round(float(v), 6) for v in t_ec],
            'rpy_rad': [round(float(v), 6) for v in rpy],
        }
        with open(out_path, 'w') as f:
            yaml.safe_dump(payload, f, sort_keys=False)

        x, y, z = payload['xyz_m']
        rr, rp, ry = payload['rpy_rad']
        print("\n" + "=" * 68)
        print(f"🎉 CALIBRAZIONE COMPLETATA ({len(T_we_list)} pose, metodo migliore: {best_name})")
        print(f"   Residuo coerenza 3D: {errors[best_name]:.2f} mm  |  Confronto: {payload['all_methods_rms_mm']}")
        print(f"   File salvato: {out_path}")
        print("\n📌 Comando static_transform_publisher pronto:")
        print(
            f"   ros2 run tf2_ros static_transform_publisher "
            f"--x {x} --y {y} --z {z} --roll {rr} --pitch {rp} --yaw {ry} "
            f"--frame-id {args.ee_frame} --child-frame-id calibrated_camera_optical_frame"
        )
        print("\n📌 Poi avvia ChessUr5e puntando a quel frame:")
        print("   ./start_real.sh -f calibrated_camera_optical_frame")
        print("=" * 68)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
