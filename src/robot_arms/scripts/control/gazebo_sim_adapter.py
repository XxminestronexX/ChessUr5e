"""
Adapter per separare il soft-attach simulato in Gazebo dal controllo su robot reale.

In simulazione (`GazeboSimAdapter`), i pezzi vengono agganciati/sganciati tramite
il servizio Gazebo `/world/empty/set_pose` (`SetEntityPose`) durante il trasporto.
Sul robot reale (`RealRobotAdapter`), tutte le operazioni di attach/detach simulato
sono no-op: la presa avviene fisicamente tramite la pinza Robotiq Hand-E e non è
richiesta alcuna dipendenza da `ros_gz_interfaces`.
"""
import math
import time


class RealRobotAdapter:
    """Adapter no-op per esecuzione su robot reale (nessuna dipendenza da Gazebo)."""

    is_simulation = False

    def prepare_piece(self, piece_name: str, x: float, y: float, board_z: float) -> None:
        return

    def attach_piece(self, piece_name: str, is_black: bool, grasp_offset: float) -> None:
        return

    def sync_attached_piece(self, tf_buffer) -> None:
        return

    def detach_piece(self, piece_name: str, is_black: bool, dst_x: float, dst_y: float, board_z: float) -> None:
        return


class GazeboSimAdapter(RealRobotAdapter):
    """Adapter per simulazione Gazebo: gestisce soft-attach e snap dei pezzi via SetEntityPose."""

    is_simulation = True

    def __init__(self, node, get_chessboard_world_pose_fn):
        self.node = node
        self._get_chessboard_world_pose = get_chessboard_world_pose_fn
        self.attached_piece = None
        self.attached_is_black = False
        self.piece_z_offset = -0.024
        self._last_pose_update = 0.0

        self._SetEntityPose = None
        self.set_pose_client = None
        try:
            from ros_gz_interfaces.srv import SetEntityPose
            self._SetEntityPose = SetEntityPose
            self.set_pose_client = node.create_client(SetEntityPose, '/world/empty/set_pose')
        except ImportError:
            node.get_logger().warn(
                "⚠️ ros_gz_interfaces non disponibile: soft-attach Gazebo disabilitato."
            )

    def _service_ready(self) -> bool:
        return (
            self._SetEntityPose is not None
            and self.set_pose_client is not None
            and self.set_pose_client.service_is_ready()
        )

    def prepare_piece(self, piece_name: str, x: float, y: float, board_z: float) -> None:
        if not self._service_ready():
            return
        req = self._SetEntityPose.Request()
        req.entity.name = piece_name
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(board_z + 1.0 + 0.0002)
        req.pose.orientation.z = math.sin(-math.pi / 4.0)
        req.pose.orientation.w = math.cos(-math.pi / 4.0)
        self.set_pose_client.call_async(req)

    def attach_piece(self, piece_name: str, is_black: bool, grasp_offset: float) -> None:
        self.piece_z_offset = -grasp_offset
        self.attached_is_black = is_black
        self.attached_piece = piece_name

    def sync_attached_piece(self, tf_buffer) -> None:
        if self.attached_piece is None or not self._service_ready():
            return
        now_mono = time.monotonic()
        if (now_mono - self._last_pose_update) < 0.05:
            return
        self._last_pose_update = now_mono
        try:
            import rclpy.time
            t = tf_buffer.lookup_transform('world', 'hande_tcp_link', rclpy.time.Time())
            req = self._SetEntityPose.Request()
            req.entity.name = self.attached_piece
            req.pose.position.x = float(t.transform.translation.x)
            req.pose.position.y = float(t.transform.translation.y)

            # Il pezzo non deve MAI scendere sotto il piano superiore della scacchiera (1.0112)
            min_resting_z = 1.0112
            piece_z = t.transform.translation.z + 1.0 + self.piece_z_offset
            req.pose.position.z = float(max(min_resting_z, piece_z))

            yaw = math.pi / 2.0 if self.attached_is_black else -math.pi / 2.0
            req.pose.orientation.x = 0.0
            req.pose.orientation.y = 0.0
            req.pose.orientation.z = math.sin(yaw / 2.0)
            req.pose.orientation.w = math.cos(yaw / 2.0)
            self.set_pose_client.call_async(req)
        except Exception:
            pass

    def detach_piece(self, piece_name: str, is_black: bool, dst_x: float, dst_y: float, board_z: float) -> None:
        self.attached_piece = None
        if not self._service_ready():
            return
        import rclpy
        req = self._SetEntityPose.Request()
        req.entity.name = piece_name
        req.pose.position.x = float(dst_x)
        req.pose.position.y = float(dst_y)
        req.pose.position.z = 1.0112  # Quota calibrata sulla superficie della scacchiera Gazebo
        _, _, _, cb_yaw = self._get_chessboard_world_pose()
        yaw = cb_yaw + 1.5708 + (math.pi if is_black else 0.0)
        req.pose.orientation.z = math.sin(yaw / 2.0)
        req.pose.orientation.w = math.cos(yaw / 2.0)
        fut = self.set_pose_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=2.0)
