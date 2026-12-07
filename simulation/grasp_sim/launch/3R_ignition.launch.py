#!/usr/bin/env python3
import xacro
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.substitutions import PathJoinSubstitution, Command
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


# ---------------- LAUNCH DESCRIPTION ----------------
def generate_launch_description():
    # ---------------------------- File Paths ----------------------------
    pkg_share = FindPackageShare('grasp_sim')
    model_path = PathJoinSubstitution([pkg_share, 'models'])
    urdf_file = PathJoinSubstitution([pkg_share, 'description', 'urdf', '3R_description.urdf.xacro'])
    bridge_params = os.path.join(get_package_share_directory('grasp_sim'), 'config', 'gz_bridge.yaml')

    # --------------------------- Spawn Entity ---------------------------
    share_dir = os.path.join(get_package_share_directory('grasp_sim'))
    urdf_file_path = os.path.join(share_dir, 'description', 'urdf', '3R_description.urdf.xacro')
    doc = xacro.parse(open(urdf_file_path))
    xacro.process_doc(doc)

    # Load MANTIS Xacro
    mantis_urdf_path = os.path.join(share_dir, 'description', 'urdf', 'mantis_description.urdf.xacro')
    mantis_doc = xacro.parse(open(mantis_urdf_path))
    cube_urdf_path = os.path.join(share_dir, 'description', 'urdf', 'object_description.urdf.xacro')
    cube_doc = xacro.parse(open(cube_urdf_path))
    xacro.process_doc(cube_doc)
    xacro.process_doc(mantis_doc)

    # Spawn entity in posizione fissa
    ignition_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-string', doc.toxml(),
            '-name', 'GRASP-arm',
            '-allow_renaming', 'false',
        ]
    )

    mantis_spawn_entity = Node(
    package='ros_gz_sim',
    executable='create',
    output='screen',
    arguments=[
        '-string', mantis_doc.toxml(),
        '-name', 'mantis',
        '-allow_renaming', 'false',
        ]
    )

    cube_spawn_entity = Node(
    package='ros_gz_sim',
    executable='create',
    output='screen',
    arguments=[
        '-string', cube_doc.toxml(),
        '-name', 'target_cube',
    ]
)

    # ---------------------- Launch State Publisher ----------------------
    robot_description = {"robot_description": Command(['xacro ', urdf_file])}
    
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # ----------------------- Activate Controllers -----------------------
    load_joint_state_broadcaster = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'run', 'controller_manager', 'spawner', 'joint_state_broadcaster', '--switch-timeout', '100'],
            output='screen',
        )]
    )

    load_arm_controller = TimerAction(
        period=5.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'run', 'controller_manager', 'spawner', 'arm_controller', '--switch-timeout', '100'],
            output='screen',
        )],
    )

    pd_controller_node = Node(
        package='grasp_sim',
        executable='pd_controller',
        name='pd_controller',
        output='screen',
        parameters=[{'Kp': 5.0, 'Kd': 0.1}]
    )

    # -------------------------- Camera Pop-Up --------------------------
    camera_left_view = Node(
        package='image_view',
        executable='image_view',
        name='image_view_left',
        arguments=['--ros-args', '-r', 'image:=/camera_left/image_raw'],
        output='screen'
    )

    camera_right_view = Node(
        package='image_view',
        executable='image_view',
        name='image_view_right',
        arguments=['--ros-args', '-r', 'image:=/camera_right/image_raw'],
        output='screen'
    )

    delayed_camera_left = TimerAction(
        period=7.0,
        actions=[camera_left_view]
    )

    delayed_camera_right = TimerAction(
        period=7.0,
        actions=[camera_right_view]
    )

    # -------------------------- Start Encoders --------------------------
    absolute_encoder_node = Node(
        package='grasp_sim',
        executable='absolute_encoder'
    )

    incremental_encoder_node = Node(
        package='grasp_sim',
        executable='incremental_encoder'
    )

    # --------------------- Launch Gazebo/ROS2 Bridge --------------------
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',]
    )

    # ------------------------------ Output ------------------------------
    return LaunchDescription([
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=model_path),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(get_package_share_directory('ros_gz_sim'),
                              'launch', 'gz_sim.launch.py')]),
            launch_arguments=[('ign_args', [' -r -v 4 3R_simulation.sdf'])]),
        ignition_spawn_entity,
        mantis_spawn_entity,
        cube_spawn_entity,
        ros_gz_bridge,
        node_robot_state_publisher,
        absolute_encoder_node,
        incremental_encoder_node,
        load_joint_state_broadcaster,
        load_arm_controller,
        pd_controller_node,
        delayed_camera_left,
        delayed_camera_right,
    ])