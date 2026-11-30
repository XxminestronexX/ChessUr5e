"""Shared PyKDL kinematics and vertical orientation helpers."""
import math
import os
import subprocess
from typing import Tuple

import PyKDL
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Quaternion
from urdf_parser_py.urdf import URDF


def urdf_pose_to_kdl_frame(origin) -> PyKDL.Frame:
    if origin is None:
        return PyKDL.Frame()
    xyz = origin.xyz if origin.xyz else [0.0, 0.0, 0.0]
    rpy = origin.rpy if origin.rpy else [0.0, 0.0, 0.0]
    return PyKDL.Frame(
        PyKDL.Rotation.RPY(rpy[0], rpy[1], rpy[2]),
        PyKDL.Vector(xyz[0], xyz[1], xyz[2]),
    )


def make_vertical_orientation(cb_yaw: float) -> Quaternion:
    """Return a downward-pointing TCP quaternion aligned with the chessboard yaw."""
    ee_yaw = cb_yaw - math.pi / 2.0
    return Quaternion(x=math.cos(ee_yaw / 2.0), y=math.sin(ee_yaw / 2.0), z=0.0, w=0.0)


def build_kdl_chain(
    base_link: str = "world",
    tip_link: str = "tool0",
    tcp_z_offset: float = 0.225,
    urdf_name: str = "uclv_right_ur5e.urdf.xacro",
) -> Tuple[PyKDL.Chain, list]:
    """Load URDF via xacro and build a PyKDL Chain + actuated joint names."""
    pkg_share = get_package_share_directory("robot_arms")
    xacro_file = os.path.join(pkg_share, "urdf", urdf_name)
    urdf_str = subprocess.check_output(["xacro", xacro_file], text=True)
    robot = URDF.from_xml_string(urdf_str)

    chain_joints = []
    curr = tip_link
    while curr != base_link:
        parent_joint = next((j for j in robot.joints if j.child == curr), None)
        if parent_joint is None:
            raise RuntimeError(f"Broken URDF chain between {base_link} and {tip_link} at {curr}")
        chain_joints.append(parent_joint)
        curr = parent_joint.parent
    chain_joints.reverse()

    kdl_chain = PyKDL.Chain()
    joint_names = []
    for j in chain_joints:
        frame = urdf_pose_to_kdl_frame(j.origin)
        if j.type in ("revolute", "continuous"):
            axis = PyKDL.Vector(*(j.axis if j.axis else [0, 0, 1]))
            kdl_chain.addSegment(PyKDL.Segment(PyKDL.Joint(j.name, frame.p, frame.M * axis, PyKDL.Joint.RotAxis), frame))
            joint_names.append(j.name)
        elif j.type == "fixed":
            kdl_chain.addSegment(PyKDL.Segment(PyKDL.Joint(PyKDL.Joint.Fixed), frame))

    if tcp_z_offset != 0.0:
        kdl_chain.addSegment(
            PyKDL.Segment(PyKDL.Joint(PyKDL.Joint.Fixed), PyKDL.Frame(PyKDL.Vector(0.0, 0.0, tcp_z_offset)))
        )

    return kdl_chain, joint_names
