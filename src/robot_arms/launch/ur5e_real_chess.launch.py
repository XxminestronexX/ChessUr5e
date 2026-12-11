"""
Launch file per esecuzione su ROBOT REALE (UR5e + Robotiq Hand-E + Intel RealSense D435).

Avvia i nodi applicativi ChessUr5e (`camera_board_recognition_node.py` e `stockfish_node.py`)
con `use_sim_time: False`, senza Gazebo e senza controller simulati.

Prerequisiti attivi in altri terminali / driver hardware:
  1. Driver UR5e (`ur_robot_driver`) + MoveIt 2 (`ur_moveit_config` o `move_group`)
  2. Driver pinza Robotiq Hand-E con action `/gripper_controller/follow_joint_trajectory`
  3. Driver RealSense (`ros2 launch realsense2_camera rs_launch.py`)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declare_elo = DeclareLaunchArgument(
        'elo',
        default_value='2000',
        description='Stockfish UCI Elo rating (1320 - 3190)'
    )
    declare_image_topic = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera/camera/color/image_raw',
        description='Topic RGB della RealSense D435 reale'
    )
    declare_camera_info_topic = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera/color/camera_info',
        description='Topic CameraInfo della RealSense D435 reale'
    )
    declare_camera_frame = DeclareLaunchArgument(
        'camera_frame',
        default_value='hande_camera_color_optical_frame',
        description='Frame TF2 ottico della telecamera rispetto a world'
    )
    declare_use_optical_frame = DeclareLaunchArgument(
        'use_optical_frame',
        default_value='true',
        description='True se camera_frame e gia un frame ottico OpenCV (X right, Y down, Z fwd)'
    )

    camera_recognition_node = Node(
        package='robot_arms',
        executable='camera_board_recognition_node.py',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'image_topic': LaunchConfiguration('image_topic')},
            {'camera_info_topic': LaunchConfiguration('camera_info_topic')},
            {'camera_frame': LaunchConfiguration('camera_frame')},
            {'use_optical_frame': ParameterValue(LaunchConfiguration('use_optical_frame'), value_type=bool)},
        ],
    )

    stockfish_node = Node(
        package='robot_arms',
        executable='stockfish_node.py',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'elo': ParameterValue(LaunchConfiguration('elo'), value_type=int)},
        ],
    )

    return LaunchDescription([
        declare_elo,
        declare_image_topic,
        declare_camera_info_topic,
        declare_camera_frame,
        declare_use_optical_frame,
        camera_recognition_node,
        stockfish_node,
    ])
