#!/usr/bin/env python3
"""
Nodo ROS 2 + MoveIt 2 per eseguire mosse di scacchi in notazione UCI (es. e2e4, g1f3, b8c6)
con approccio, presa e rilascio 100% VERTICALI (end-effector parallelo all'asse Z dei pezzi).

Servizi/Action MoveIt 2:
  - /compute_ik, /compute_cartesian_path, /execute_trajectory, /move_action
"""
import math
import os
import subprocess
import sys
import time

import chess
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from robot_arms.board_geometry import (
    BOARD_TOP_Z,
    PIECE_YAW_OFFSET,
    get_aruco_world_pose,
    get_chessboard_world_pose,
    get_square_world_pose,
    is_aruco_currently_detected,
)
from robot_arms.chess_state import (
    ChessboardState,
    compute_piece_gripper_cmds_from_cad,
    parse_uci_sequence,
    uci_square_to_row_col,
)
from robot_arms.kinematics_utils import make_vertical_orientation


class MoveItUCIChessMover(Node):
    def __init__(self):
        super().__init__(
            'moveit_uci_chess_mover',
            parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)],
        )
        self.get_logger().info('♟️ Inizializzazione MoveIt 2 UCI Chess Mover...')

        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]
        self.home_q = [0.335, 0.771, -2.282, -0.377, 2.302, 1.113]
        self.current_q = list(self.home_q)
        self.current_js_msg = None

        self.piece_grasp_heights = {
            'pawn': 0.024,
            'rook': 0.030,
            'knight': 0.032,
            'bishop': 0.038,
            'queen': 0.045,
            'king': 0.050,
        }
        self.piece_gripper_cmds = compute_piece_gripper_cmds_from_cad(self.piece_grasp_heights)
        self.get_logger().info(f"🤏 Chiusura pinza CAD (0=aperta, 255=chiusa): {self.piece_gripper_cmds}")

        self.state = ChessboardState()
        self.canonical_fen_pub = self.create_publisher(String, '/chessboard/canonical_fen', 10)

        self.attached_piece = None
        self.attached_is_black = False
        self.piece_z_offset = -0.024

        self.speed_scale = self._load_speed_scale()
        self.get_logger().info(f"⚡ Velocità robot configurata: {self.speed_scale * 100:.0f}% (v={self.speed_scale:.2f})")

        self.last_aruco_pose = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.js_sub = self.create_subscription(JointState, '/joint_states', self.js_callback, 10)

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.exec_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.gripper_client = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.set_pose_client = self.create_client(SetEntityPose, '/world/empty/set_pose')
        self.camera_client = self.create_client(Trigger, '/chessboard_camera/snapshot_and_recognize')
        self.aruco_only_client = self.create_client(Trigger, '/chessboard_camera/detect_aruco_only')
        self.stockfish_client = self.create_client(Trigger, '/stockfish/compute_best_move')

    @property
    def board_state(self):
        return self.state.board_state

    @property
    def game_board(self):
        return self.state.game_board

    @staticmethod
    def _load_speed_scale() -> float:
        raw_val = os.environ.get('ROBOT_SPEED_SCALE')
        if raw_val is None:
            for candidate in (
                os.path.join(os.path.dirname(os.path.abspath(__file__)), '.sim_speed_scale'),
                os.path.join(os.getcwd(), '.sim_speed_scale'),
            ):
                if os.path.exists(candidate):
                    try:
                        with open(candidate, 'r') as f:
                            raw_val = f.read().strip()
                        break
                    except OSError:
                        pass
        try:
            val = float(raw_val) if raw_val is not None else 1.0
        except ValueError:
            val = 1.0
        return max(0.1, min(1.0, val))

    def square_to_world_xy(self, sq_str: str):
        row, col = uci_square_to_row_col(sq_str)
        return get_square_world_pose(col, row)

    def js_callback(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        if not all(j in name_to_pos for j in self.joint_names):
            return
        self.current_q = [name_to_pos[j] for j in self.joint_names]
        self.current_js_msg = msg

        if self.attached_piece is not None and self.set_pose_client.service_is_ready():
            now_mono = time.monotonic()
            if not hasattr(self, '_last_pose_update') or (now_mono - self._last_pose_update) >= 0.05:
                self._last_pose_update = now_mono
                try:
                    t = self.tf_buffer.lookup_transform('world', 'hande_tcp_link', rclpy.time.Time())
                    req = SetEntityPose.Request()
                    req.entity.name = self.attached_piece
                    req.pose.position.x = float(t.transform.translation.x)
                    req.pose.position.y = float(t.transform.translation.y)
                    min_resting_z = 1.0 + BOARD_TOP_Z
                    piece_z = t.transform.translation.z + 1.0 + self.piece_z_offset
                    req.pose.position.z = float(max(min_resting_z, piece_z))

                    cb_yaw = (
                        self.last_aruco_pose[3]
                        if self.last_aruco_pose is not None
                        else get_chessboard_world_pose()[3]
                    )
                    yaw = cb_yaw + PIECE_YAW_OFFSET + (math.pi if self.attached_is_black else 0.0)
                    req.pose.orientation.z = math.sin(yaw / 2.0)
                    req.pose.orientation.w = math.cos(yaw / 2.0)
                    self.set_pose_client.call_async(req)
                except Exception:
                    pass

    def make_vertical_pose(self, x, y, z, cb_yaw=None):
        if cb_yaw is None:
            _, _, _, cb_yaw = get_chessboard_world_pose()
        p = Pose()
        p.position.x = float(x)
        p.position.y = float(y)
        p.position.z = float(z)
        p.orientation = make_vertical_orientation(cb_yaw)
        return p

    def get_current_robot_state(self):
        rs = RobotState()
        if self.current_js_msg is not None:
            rs.joint_state = self.current_js_msg
        else:
            rs.joint_state.name = list(self.joint_names)
            rs.joint_state.position = list(self.current_q)
        return rs

    def moveit_plan_and_execute_cartesian(self, waypoints, max_step=0.01, duration_scale=1.6):
        """Pianifica ed esegue una traiettoria cartesiana tramite /compute_cartesian_path e /execute_trajectory."""
        if not self.cartesian_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Servizio MoveIt 2 /compute_cartesian_path non disponibile!")

        req = GetCartesianPath.Request()
        req.header.frame_id = 'world'
        req.group_name = 'ur_manipulator'
        req.link_name = 'hande_tcp_link'
        req.start_state = self.get_current_robot_state()
        req.waypoints = waypoints
        req.max_step = float(max_step)
        req.jump_threshold = 0.0
        req.avoid_collisions = False

        future = self.cartesian_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res is None or res.fraction < 0.90 or len(res.solution.joint_trajectory.points) == 0:
            frac = res.fraction * 100.0 if res else 0.0
            raise RuntimeError(f"MoveIt 2 Cartesian Path parziale ({frac:.1f}%). Pose fuori portata o in collisione!")

        pts = res.solution.joint_trajectory.points
        if len(pts) > 1:
            pts = pts[1:]
        n_pts = len(pts)
        effective_duration = duration_scale / self.speed_scale
        for idx, pt in enumerate(pts):
            t = effective_duration * (idx + 1) / n_pts
            sec = int(t)
            pt.time_from_start = Duration(sec=sec, nanosec=int((t - sec) * 1e9))
            pt.velocities = []
            pt.accelerations = []
        res.solution.joint_trajectory.points = pts

        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = res.solution

        if not self.exec_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Action /execute_trajectory non disponibile!")
        send_fut = self.exec_client.send_goal_async(exec_goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            raise RuntimeError("MoveIt 2 ExecuteTrajectory ha rifiutato il goal!")

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        exec_res = res_fut.result()
        if not exec_res or exec_res.result.error_code.val != 1:
            code = exec_res.result.error_code.val if exec_res else 'None'
            raise RuntimeError(f"MoveIt 2 ExecuteTrajectory fallito (error_code={code})")

        target_q = pts[-1].positions
        name_map = dict(zip(res.solution.joint_trajectory.joint_names, target_q))
        ordered_target = [name_map[j] for j in self.joint_names]
        t_wait = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t_wait) < 1.5:
            rclpy.spin_once(self, timeout_sec=0.02)
            if max(abs(self.current_q[i] - ordered_target[i]) for i in range(6)) < 0.03:
                break

    def moveit_move_to_joint_pose(self, q_target):
        """Pianifica ed esegue un movimento nello spazio dei giunti tramite /move_action (OMPL)."""
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Action /move_action non disponibile!")
        goal = MoveGroup.Goal()
        goal.request.group_name = 'ur_manipulator'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 2.0
        goal.request.max_velocity_scaling_factor = 0.5 * self.speed_scale
        goal.request.max_acceleration_scaling_factor = 0.5 * self.speed_scale

        c = Constraints()
        for j_name, j_val in zip(self.joint_names, q_target):
            jc = JointConstraint()
            jc.joint_name = j_name
            jc.position = float(j_val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints.append(c)

        send_fut = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            raise RuntimeError("MoveIt 2 /move_action goal rifiutato!")
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        mg_res = res_fut.result()
        if not mg_res or mg_res.result.error_code.val != 1:
            code = mg_res.result.error_code.val if mg_res else 'None'
            raise RuntimeError(f"MoveIt 2 /move_action fallito (error_code={code})")

    def solve_ik(self, pose_msg):
        """Risolve la cinematica inversa (IK) per una posa cartesiana Pose."""
        if not self.ik_client.wait_for_service(timeout_sec=3.0):
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = 'ur_manipulator'
        req.ik_request.pose_stamped.header.frame_id = 'world'
        req.ik_request.pose_stamped.pose = pose_msg
        req.ik_request.robot_state = self.get_current_robot_state()
        req.ik_request.avoid_collisions = False
        req.ik_request.timeout.sec = 1

        fut = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res and res.error_code.val == 1:
            name_to_pos = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            return [name_to_pos[j] for j in self.joint_names]
        return None

    def _move_cartesian_or_ik(self, pose_msg, max_step=0.015, duration_scale=0.8):
        try:
            self.moveit_plan_and_execute_cartesian([pose_msg], max_step=max_step, duration_scale=duration_scale)
        except RuntimeError as e:
            self.get_logger().warn(f'⚠️ Traiettoria cartesiana parziale ({e}). Fallback OMPL...')
            q_sol = self.solve_ik(pose_msg)
            if q_sol is None:
                raise
            self.moveit_move_to_joint_pose(q_sol)

    @staticmethod
    def gripper_cmd_to_stroke(cmd_0_255: int) -> float:
        """Converte comando Robotiq Hand-E [0..255] in corsa singolo jaw [m]."""
        cmd = max(0, min(255, int(round(cmd_0_255))))
        return 0.025 * (1.0 - cmd / 255.0)

    def set_gripper_cmd(self, cmd_0_255: int, duration_sec=0.35):
        self.set_gripper(self.gripper_cmd_to_stroke(cmd_0_255), duration_sec=duration_sec)

    def set_gripper(self, stroke_val, duration_sec=0.35):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['hande_joint', 'hande_base_to_hande_jaw2_link']

        effective_duration = duration_sec / self.speed_scale
        pt = JointTrajectoryPoint()
        pt.positions = [float(stroke_val), float(stroke_val)]
        sec = int(effective_duration)
        pt.time_from_start = Duration(sec=sec, nanosec=int((effective_duration - sec) * 1e9))
        goal.trajectory.points.append(pt)

        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Action /gripper_controller/follow_joint_trajectory non disponibile!")
        fut = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        gh = fut.result()
        if not gh or not gh.accepted:
            raise RuntimeError("Goal gripper rifiutato!")
        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        grip_res = res_fut.result()
        if not grip_res or grip_res.result.error_code != 0:
            code = grip_res.result.error_code if grip_res else 'None'
            raise RuntimeError(f"Gripper action fallita (error_code={code})")

    def pick_and_place_piece(self, piece_name, ptype, is_black, src_x, src_y, dst_x, dst_y, board_z, is_capture=False):
        """Esegue un ciclo completo Pick & Place 100% verticale tramite MoveIt 2."""
        hover_z = board_z + 0.160
        grasp_offset = self.piece_grasp_heights.get(ptype, 0.025)
        grasp_z = board_z + grasp_offset

        self.set_gripper_cmd(0, duration_sec=0.35)
        self.get_logger().info(f'   [MoveIt 2] Approccio sopra ({src_x:.3f}, {src_y:.3f}, Z={hover_z*1000:.0f}mm)...')
        self._move_cartesian_or_ik(self.make_vertical_pose(src_x, src_y, hover_z), max_step=0.015, duration_scale=0.8)

        self.get_logger().info(f'   [MoveIt 2] Discesa VERTICALE su {piece_name} (Z={grasp_z*1000:.0f}mm)...')
        self.moveit_plan_and_execute_cartesian(
            [self.make_vertical_pose(src_x, src_y, grasp_z)], max_step=0.01, duration_scale=0.6
        )

        close_cmd = self.piece_gripper_cmds.get(ptype, 200)
        self.get_logger().info(f'   [MoveIt 2] Presa {piece_name} ({ptype}) -> cmd={close_cmd}/255...')
        self.set_gripper_cmd(close_cmd, duration_sec=0.35)
        self.piece_z_offset = -grasp_offset
        self.attached_is_black = is_black
        self.attached_piece = piece_name

        self.get_logger().info(f'   [MoveIt 2] Sollevamento VERTICALE a Z={hover_z*1000:.0f}mm...')
        self.moveit_plan_and_execute_cartesian(
            [self.make_vertical_pose(src_x, src_y, hover_z)], max_step=0.01, duration_scale=0.6
        )

        dst_hover_z = max(hover_z, 0.100 + grasp_offset + 0.080) if is_capture else hover_z
        self.get_logger().info(f'   [MoveIt 2] Trasporto aereo sopra ({dst_x:.3f}, {dst_y:.3f}, Z={dst_hover_z*1000:.0f}mm)...')
        self._move_cartesian_or_ik(self.make_vertical_pose(dst_x, dst_y, dst_hover_z), max_step=0.015, duration_scale=0.8)

        deposit_z = (0.100 + grasp_offset + 0.015) if is_capture else (grasp_z + 0.005)
        self.get_logger().info(f'   [MoveIt 2] Discesa VERTICALE di deposito (Z={deposit_z*1000:.0f}mm)...')
        self.moveit_plan_and_execute_cartesian(
            [self.make_vertical_pose(dst_x, dst_y, deposit_z)], max_step=0.01, duration_scale=0.6
        )

        self.get_logger().info(f'   [MoveIt 2] Rilascio {piece_name}...')
        self.set_gripper_cmd(0, duration_sec=0.35)
        self.attached_piece = None
        if not is_capture and self.set_pose_client.service_is_ready():
            req = SetEntityPose.Request()
            req.entity.name = piece_name
            req.pose.position.x = float(dst_x)
            req.pose.position.y = float(dst_y)
            req.pose.position.z = 1.0 + BOARD_TOP_Z
            _, _, _, cb_yaw = get_chessboard_world_pose()
            yaw = cb_yaw + PIECE_YAW_OFFSET + (math.pi if is_black else 0.0)
            req.pose.orientation.z = math.sin(yaw / 2.0)
            req.pose.orientation.w = math.cos(yaw / 2.0)
            fut = self.set_pose_client.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)

        self.get_logger().info(f'   [MoveIt 2] Disimpegno VERTICALE (Z={dst_hover_z*1000:.0f}mm)...')
        self.moveit_plan_and_execute_cartesian(
            [self.make_vertical_pose(dst_x, dst_y, dst_hover_z)], max_step=0.01, duration_scale=0.6
        )

    def execute_uci_move(self, uci_move: str):
        uci_move = uci_move.strip().lower()
        if len(uci_move) < 4:
            raise ValueError(f"Mossa UCI '{uci_move}' non valida! Esempio valido: e2e4, g1f3, b8c6.")

        self.get_logger().info("🎯 [Pre-Motion Scan] Inquadratura ottica dell'ArUco per validare il riferimento cartesiano...")
        self.check_and_update_aruco_pose()

        plan = self.state.resolve_move_plan(uci_move)
        src_sq, dst_sq = plan['src_sq'], plan['dst_sq']
        src_x, src_y, board_z = self.square_to_world_xy(src_sq)
        dst_x, dst_y, _ = self.square_to_world_xy(dst_sq)

        self.get_logger().info(
            f"♟️ Esecuzione mossa UCI '{uci_move.upper()}': '{plan['src_name']}' ({plan['src_type']}) "
            f"da {src_sq.upper()} a {dst_sq.upper()}"
        )

        if plan['capture_sq'] and plan['capture_info']:
            cap_name, cap_type, cap_black = plan['capture_info']
            cap_x, cap_y, _ = self.square_to_world_xy(plan['capture_sq'])
            grave_x, grave_y = self.state.get_capture_deposit_slot(cap_black)
            self.get_logger().info(
                f"⚔️ Rimozione verticale di '{cap_name}' in {plan['capture_sq'].upper()} -> "
                f"cimitero ({grave_x:.3f}, {grave_y:.3f})..."
            )
            self.pick_and_place_piece(
                cap_name, cap_type, cap_black, cap_x, cap_y, grave_x, grave_y, board_z, is_capture=True
            )

        self.pick_and_place_piece(
            plan['src_name'], plan['src_type'], plan['src_black'], src_x, src_y, dst_x, dst_y, board_z
        )

        if plan['rook_move'] and plan['rook_info']:
            r_src_sq, r_dst_sq = plan['rook_move']
            r_name, r_type, r_black = plan['rook_info']
            r_src_x, r_src_y, _ = self.square_to_world_xy(r_src_sq)
            r_dst_x, r_dst_y, _ = self.square_to_world_xy(r_dst_sq)
            self.get_logger().info(f"🏰 Arrocco: spostamento torre '{r_name}' da {r_src_sq.upper()} a {r_dst_sq.upper()}...")
            self.pick_and_place_piece(r_name, r_type, r_black, r_src_x, r_src_y, r_dst_x, r_dst_y, board_z)

        self.state.commit_move(plan, uci_move)
        self.canonical_fen_pub.publish(String(data=self.state.game_board.fen()))
        self.get_logger().info(f"📜 [Partita FIDE] Mossa {uci_move.upper()} registrata. FEN: {self.state.game_board.fen()}")

        self.set_gripper(0.0, duration_sec=0.25)
        self.move_to_inspection_and_align()
        self.get_logger().info(f"✅ Mossa UCI '{uci_move.upper()}' completata con MoveIt 2!")

    def apply_human_move(self, uci_move: str):
        """Registra la mossa dell'umano nella mappa interna e nel FEN canonico senza muovere il robot."""
        uci_move = uci_move.strip().lower()
        plan = self.state.resolve_move_plan(uci_move)
        self.state.commit_move(plan, uci_move)
        self.canonical_fen_pub.publish(String(data=self.state.game_board.fen()))
        self.get_logger().info(f"📜 [Partita FIDE] Mossa Umano {uci_move.upper()} registrata. FEN: {self.state.game_board.fen()}")

    def trigger_aruco_detection_only(self):
        """Richiede al nodo camera unicamente il rilevamento del Marker ArUco."""
        if not self.aruco_only_client.service_is_ready():
            self.aruco_only_client.wait_for_service(timeout_sec=1.5)

        if self.aruco_only_client.service_is_ready():
            fut = self.aruco_only_client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            if fut.done() and fut.result():
                return fut.result().success
        else:
            self.trigger_camera_recognition()
            return is_aruco_currently_detected()
        return False

    def explore_and_locate_aruco(self):
        """Scansiona i settori del piano di lavoro per localizzare il marker ArUco."""
        self.get_logger().info("🔍 [Exploration Mode] Avvio scansione dello spazio per localizzare il Marker ArUco...")
        scan_waypoints = [
            ("Settore Centrale/ArUco", -0.76, -0.32, 0.58),
            ("Settore Posteriore", -0.84, -0.32, 0.58),
            ("Settore Sinistro", -0.70, -0.15, 0.58),
            ("Settore Destro", -0.70, -0.42, 0.58),
            ("Settore Anteriore", -0.55, -0.22, 0.58),
        ]

        for sector_name, sx, sy, sz in scan_waypoints:
            self.get_logger().info(f"   🔎 Scansione ottica verso: {sector_name} ({sx:.2f}, {sy:.2f}, Z={sz:.2f}m)...")
            p = self.make_vertical_pose(sx, sy, sz, cb_yaw=math.pi)
            self._move_cartesian_or_ik(p, max_step=0.02, duration_scale=1.0)

            if self.trigger_aruco_detection_only() or is_aruco_currently_detected():
                ax, ay, az, ar_yaw = get_aruco_world_pose()
                self.get_logger().info(
                    f"🎯 [ArUco Individuato!] {sector_name}: Pos=({ax:.3f}, {ay:.3f}, {az:.3f}), "
                    f"Yaw={math.degrees(ar_yaw):.1f}°"
                )
                return True

        self.get_logger().warn("⚠️ [Exploration Mode] Marker ArUco non trovato nei settori standard.")
        return False

    def check_and_update_aruco_pose(self, force: bool = False):
        """Verifica se la terna ArUco ha subito traslazione o rotazione e aggiorna il riferimento."""
        self.trigger_aruco_detection_only()
        if not is_aruco_currently_detected():
            self.get_logger().warn("⚠️ ArUco non visibile nella visuale corrente. Attivazione scansione settori...")
            self.explore_and_locate_aruco()

        ax, ay, az, ar_yaw = get_aruco_world_pose()
        if self.last_aruco_pose is None or force:
            self.last_aruco_pose = (ax, ay, az, ar_yaw)
            self.get_logger().info(
                f"📍 [ArUco Baseline] Terna acquisita: Pos=({ax:.3f}, {ay:.3f}, {az:.3f}), Yaw={math.degrees(ar_yaw):.1f}°"
            )
            return True

        old_ax, old_ay, _, old_yaw = self.last_aruco_pose
        delta_pos = math.hypot(ax - old_ax, ay - old_ay)
        delta_yaw = (ar_yaw - old_yaw + math.pi) % (2.0 * math.pi) - math.pi
        delta_deg = abs(math.degrees(delta_yaw))

        if delta_pos > 0.0015 or delta_deg > 0.15:
            self.get_logger().info(
                f"🔄 [Cambiamento Terna ArUco] Δpos={delta_pos*1000:.1f} mm, Δyaw={delta_deg:.2f}°!"
            )
            self.last_aruco_pose = (ax, ay, az, ar_yaw)
            return True
        self.get_logger().info(f"✅ [Terna ArUco Convalidata] Stabile (Δpos={delta_pos*1000:.1f}mm, Δyaw={delta_deg:.2f}°).")
        return False

    def move_to_inspection_and_align(self, force_align: bool = False):
        """Sposta il braccio in posa di ispezione, si allinea su ArUco ed esegue il riconoscimento FEN."""
        self.get_logger().info('🔭 [Ispezione Autonoma] Spostamento in Inspection Pose (-0.76, -0.32, 0.58m)...')
        insp_pose = self.make_vertical_pose(-0.76, -0.32, 0.58, cb_yaw=math.pi)
        self._move_cartesian_or_ik(insp_pose, max_step=0.02, duration_scale=1.2)

        self.check_and_update_aruco_pose(force=force_align)

        ax, ay, az_world, ar_yaw = get_aruco_world_pose()
        rx, ry, rz = -0.08, -0.23, 0.50
        px = ax + (rx * math.cos(ar_yaw)) - (ry * math.sin(ar_yaw))
        py = ay + (rx * math.sin(ar_yaw)) + (ry * math.cos(ar_yaw))
        pz = (az_world - 1.0) + rz if az_world > 0.5 else az_world + rz

        servo_pose = self.make_vertical_pose(px, py, pz, cb_yaw=ar_yaw)
        self.get_logger().info(f'🎯 [Visual Servoing] Allineamento ortogonale su ArUco (Yaw={math.degrees(ar_yaw):.1f}°)...')
        self._move_cartesian_or_ik(servo_pose, max_step=0.02, duration_scale=1.2)

        self.get_logger().info('♟️ [ChessQueries] Avvio acquisizione e riconoscimento FEN...')
        fen_valid, det_move, det_fen = self.trigger_camera_recognition()

        if not fen_valid:
            self.get_logger().warn("🔄 [Multi-Angle Acquisition] Riconoscimento incerto. Micro-scatti angolati...")
            for jx, jy, jz in [(0.0, 0.0, 0.54), (0.03, 0.0, 0.50), (-0.03, 0.0, 0.50)]:
                rpz = (az_world - 1.0) + jz if az_world > 0.5 else az_world + jz
                retry_p = self.make_vertical_pose(px + jx, py + jy, rpz, cb_yaw=ar_yaw)
                try:
                    self.moveit_plan_and_execute_cartesian([retry_p], max_step=0.015, duration_scale=0.8)
                    fen_valid, det_move, det_fen = self.trigger_camera_recognition()
                    if fen_valid:
                        self.get_logger().info("🎉 [Multi-Angle Success] Scatto angolato convalidato!")
                        break
                except Exception as e:
                    self.get_logger().warn(f"Scatto angolato fallito: {e}")
        return fen_valid, det_move, det_fen

    def initial_calibration_and_mapping(self):
        """Esplorazione e mappatura iniziale della scacchiera tramite ArUco."""
        print("\n" + "=" * 68)
        print("🎯   ESPLORAZIONE SPAZIO & MAPPATURA SCACCHIERA TRAMITE ARUCO   🎯")
        print("=" * 68)
        self.canonical_fen_pub.publish(String(data=self.state.game_board.fen()))
        self.move_to_inspection_and_align(force_align=True)
        ax, ay, _, ar_yaw = get_aruco_world_pose()
        print(f"📍 Terna ArUco identificata: X={ax:.3f} m, Y={ay:.3f} m, Yaw={math.degrees(ar_yaw):.1f}°")
        print("=" * 68 + "\n")

    def get_stockfish_best_move(self):
        """Richiede al nodo Stockfish 16 la contromossa migliore per il Nero."""
        if not self.stockfish_client.service_is_ready():
            self.stockfish_client.wait_for_service(timeout_sec=5.0)
        if not self.stockfish_client.service_is_ready():
            self.get_logger().error("❌ Servizio Stockfish non disponibile!")
            return None

        fut = self.stockfish_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        if fut.done() and fut.result():
            res = fut.result()
            if res.success:
                return res.message.strip().lower()
            self.get_logger().warn(f"Stockfish: {res.message}")
        return None

    def trigger_camera_recognition(self) -> tuple[bool, str, str]:
        """Richiede al nodo camera D435 uno snapshot e il riconoscimento FEN."""
        if not self.camera_client.service_is_ready():
            self.camera_client.wait_for_service(timeout_sec=1.5)

        if not self.camera_client.service_is_ready():
            self.get_logger().warn("⚠️ Servizio camera non rilevato (/chessboard_camera/snapshot_and_recognize offline).")
            return False, "", ""

        self.get_logger().info("📸 [Camera D435] Richiesta snapshot e riconoscimento ChessQueries...")
        fut = self.camera_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=40.0)
        if not fut.done():
            self.get_logger().warn("⚠️ Timeout attesa risposta da camera_board_recognition_node.")
            return False, "", ""

        res = fut.result()
        if res and res.success:
            self.get_logger().info(f"🎯 [Visione D435 + ChessQueries] {res.message}")
            parts = res.message.split('|')
            det_move = parts[0].strip() if len(parts) > 1 else ""
            det_fen = parts[1].strip() if len(parts) > 1 else res.message
            return True, det_move, det_fen

        self.get_logger().warn(f"⚠️ Riconoscimento FEN incerto: {res.message if res else 'Nessuna risposta'}")
        return False, "", ""

    def wait_ready(self):
        self.get_logger().info('⏳ Connessione a Gazebo (/joint_states) e MoveIt 2 (/compute_cartesian_path)...')
        t0 = time.monotonic()
        last_warn = t0
        while rclpy.ok() and (self.current_js_msg is None or self.get_clock().now().nanoseconds == 0):
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - last_warn >= 5.0:
                last_warn = now
                missing = [m for m, ok in [('/joint_states', self.current_js_msg is not None),
                                           ('/clock', self.get_clock().now().nanoseconds != 0)] if not ok]
                self.get_logger().warn(f"⏳ In attesa di: {', '.join(missing)}")
            if now - t0 >= 30.0:
                self.get_logger().error("⚠️ Timeout attesa /joint_states e /clock dopo 30s!")
                break
        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().warn("⚠️ Servizio /compute_cartesian_path non ancora disponibile.")
        if not self.exec_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().warn("⚠️ Action /execute_trajectory non ancora disponibile.")
        self.get_logger().info('✅ MoveIt 2 e Gazebo pronti!')


def main(args=None):
    rclpy.init(args=args)
    node = MoveItUCIChessMover()
    shutdown_requested = False
    try:
        node.wait_ready()

        cli_args = [a for a in sys.argv[1:] if not a.startswith('-')]
        cli_moves = []
        if cli_args:
            try:
                cli_moves = parse_uci_sequence(" ".join(cli_args))
            except ValueError as e:
                node.get_logger().error(f"Argomenti CLI non validi: {e}")
                return

        node.initial_calibration_and_mapping()

        if cli_moves:
            print(f"♟️ Sequenza di {len(cli_moves)} mosse: {' -> '.join(m.upper() for m in cli_moves)}")
            for idx, m in enumerate(cli_moves, 1):
                print(f"\n▶️ [{idx}/{len(cli_moves)}] Esecuzione mossa: {m.upper()}")
                node.execute_uci_move(m)
            return

        print("\n" + "=" * 68)
        print("♟️   PARTITA: UMANO (BIANCO) vs ROBOT UR5e + STOCKFISH 16 (NERO)   ♟️")
        print("=" * 68)
        print("Comandi: [INVIO]=visione D435 | 'e2e4'=mossa simulata | 'rotate 25'=ruota | 'stop'=esci")
        print("=" * 68)

        while rclpy.ok():
            try:
                user_input = input("\n👉 [TURNO UMANO - BIANCO] Muovi e premi [INVIO] (o comando/'stop'): ").strip()
            except EOFError:
                break
            if user_input.lower() in ('q', 'quit', 'exit', 'stop'):
                shutdown_requested = True
                break

            if user_input.lower().startswith('rotate'):
                tokens = user_input.split()
                delta_deg = 25.0
                if len(tokens) > 1:
                    try:
                        delta_deg = float(tokens[1])
                    except ValueError:
                        print(f"⚠️ Valore gradi non valido: '{tokens[1]}'. Uso 25°.")
                try:
                    from rotate_chessboard import ChessboardRotator
                    rotator = ChessboardRotator()
                    rotator.rotate_board_and_pieces(delta_deg, board_state=node.board_state, game_board=node.game_board)
                    rotator.destroy_node()
                    print("✅ Scacchiera e pezzi ruotati in Gazebo!")
                except Exception as e:
                    node.get_logger().error(f"Errore durante la rotazione: {e}")
                continue

            if not user_input:
                print("\n📸 [Ispezione Visiva] Rilevamento mossa umano dalla telecamera...")
                node.canonical_fen_pub.publish(String(data=node.state.game_board.fen()))
                ok, det_move, _ = node.move_to_inspection_and_align()
                if not ok or not det_move:
                    print("⚠️ [Visione Camera] Nessuna mossa rilevata! Riprova premendo [INVIO].")
                    continue
                if chess.Move.from_uci(det_move) not in node.game_board.legal_moves:
                    print(f"⚠️ [Mossa Illegale] '{det_move.upper()}' non è legale! Correggi e riprova.")
                    continue
                print(f"\n🎯 [VISIONE REAL-TIME]: Mossa Umano: \033[1;32m{det_move.upper()}\033[0m")
                node.apply_human_move(det_move)
            else:
                try:
                    moves = parse_uci_sequence(user_input)
                except ValueError as e:
                    print(f"⚠️ {e}")
                    continue
                for m in moves:
                    if chess.Move.from_uci(m) not in node.game_board.legal_moves:
                        print(f"⚠️ [Mossa Illegale] '{m.upper()}' non è legale in questa posizione (turno: {'Bianco' if node.game_board.turn == chess.WHITE else 'Nero'}).")
                        break
                    try:
                        node.execute_uci_move(m)
                    except Exception as e:
                        node.get_logger().error(f"Errore esecuzione mossa '{m}': {e}")
                        break

                if node.game_board.turn == chess.WHITE:
                    continue
                try:
                    wait_enter = input("\n👉 Premi [INVIO] per far giocare Stockfish (o 'stop'): ").strip()
                except EOFError:
                    break
                if wait_enter.lower() in ('q', 'quit', 'exit', 'stop'):
                    shutdown_requested = True
                    break

            print("\n🤖 [TURNO ROBOT - NERO]: Stockfish 16 sta calcolando la contromossa...")
            best_move = node.get_stockfish_best_move()
            if best_move:
                print(f"💡 Stockfish: \033[1;32m{best_move.upper()}\033[0m")
                try:
                    node.execute_uci_move(best_move)
                except Exception as e:
                    node.get_logger().error(f"Errore esecuzione mossa Stockfish '{best_move}': {e}")
            else:
                print("⚠️ Stockfish non ha generato una mossa (partita finita o attesa posizione valida).")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if shutdown_requested:
            print("🛑 Chiusura simulazione e finestra camera...")
            stop_script = os.path.join(os.getcwd(), "stop_sim.sh")
            if os.path.exists(stop_script):
                subprocess.run(["bash", stop_script], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            else:
                subprocess.run(
                    ["pkill", "-f", "camera_board_recognition_node|stockfish_node|gz sim|move_group|parameter_bridge|robot_state_publisher"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )


if __name__ == '__main__':
    main()
