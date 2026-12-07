#!/usr/bin/env python3 
import os
import launch
import launch_ros
from launch_ros.actions import Node 
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    # ------------------- File Paths -------------------
    pkg_share = launch_ros.substitutions.FindPackageShare(package='grasp_sim').find('grasp_sim')
  
    urdf_file = os.path.join(pkg_share, 'description', 'urdf', '3R_description.urdf')
    print("Caricando il file URDF da:", urdf_file)
    rviz_config_file = os.path.join(pkg_share, 'config', '3R.rviz')
    
    # ---------------- State Publishers ----------------
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', urdf_file])}] 
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
    )

    # ----------------- Visualization ------------------
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        output='screen'
    )

    # -------------------- Output ----------------------
    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='rvizconfig',
            default_value=rviz_config_file,
            description='Absolute path to RViz config file'
        ),

        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node,
    ])