import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    declare_elo_arg = DeclareLaunchArgument(
        'elo',
        default_value='2000',
        description='Stockfish UCI Elo rating (1320 - 3190)'
    )
    elo_config = LaunchConfiguration('elo')

    package_name = 'robot_arms'
    pkg_share = FindPackageShare(package=package_name).find(package_name)

    robot_xacro_path = os.path.join(pkg_share, 'urdf', 'uclv_right_ur5e.urdf.xacro')
    board_xacro_path = os.path.join(pkg_share, 'urdf', 'chessboard.urdf.xacro')

    # Configurazione percorsi risorse Gazebo Sim
    set_env_install = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg_share))

    robot_description_content = Command(['xacro ', robot_xacro_path])
    robot_description = {'robot_description': robot_description_content}

    # Nodo MoveIt 2: move_group (incluso da move_group.launch.py)
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'move_group.launch.py')
        )
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}],
    )

    world_sdf_path = os.path.join(pkg_share, 'worlds', 'chess_world.sdf')

    # Core Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            FindPackageShare('ros_gz_sim').find('ros_gz_sim'), 'launch', 'gz_sim.launch.py'
        )]),
        launch_arguments={'gz_args': f'-r {world_sdf_path}'}.items()
    )

    # Spawn Robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'ur5e_robot', '-topic', 'robot_description', '-x', '0.0', '-y', '0.0', '-z', '1.0'],
        output='screen'
    )

    # Bridge ROS-Gazebo (Clock + SetEntityPose + DeleteEntity per catture + Camera D435)
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/world/empty/set_pose@ros_gz_interfaces/srv/SetEntityPose',
            '/world/empty/remove@ros_gz_interfaces/srv/DeleteEntity',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen'
    )

    # Spawners ROS 2 Control
    controller_nodes = [
        Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"]),
        Node(package="controller_manager", executable="spawner", arguments=["arm_controller"]),
        Node(package="controller_manager", executable="spawner", arguments=["gripper_controller"]),
    ]

    # Coordinate Scacchiera Ottimizzate (-0.58, -0.22, 1.01)
    BOARD_X = -0.58
    BOARD_Y = -0.22
    BOARD_Z = 1.01
    BOARD_ROLL = 0.0
    BOARD_PITCH = 0.0
    BOARD_YAW = 3.14159

    chessboard_description = Command(['xacro ', board_xacro_path])
    spawn_chessboard = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'chessboard',
            '-string', chessboard_description,
            '-x', str(BOARD_X), '-y', str(BOARD_Y), '-z', str(BOARD_Z),
            '-R', str(BOARD_ROLL), '-P', str(BOARD_PITCH), '-Y', str(BOARD_YAW)
        ],
        output='screen'
    )

    camera_node = Node(
        package='robot_arms',
        executable='camera_board_recognition_node.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    stockfish_node = Node(
        package='robot_arms',
        executable='stockfish_node.py',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'elo': ParameterValue(elo_config, value_type=int)},
        ],
    )

    launch_nodes = [
        declare_elo_arg,
        set_env_install,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        spawn_chessboard,
        clock_bridge,
        move_group,
        camera_node,
        stockfish_node,
    ] + controller_nodes

    return LaunchDescription(launch_nodes)
