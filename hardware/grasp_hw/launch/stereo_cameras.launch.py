from launch import LaunchDescription  # type: ignore
from launch_ros.actions import Node  # type: ignore
from ament_index_python.packages import get_package_share_directory  # type: ignore
from launch.substitutions import LaunchConfiguration  # type: ignore
from launch.actions import DeclareLaunchArgument, LogInfo  # type: ignore
import os, yaml


def load_params(config_file, node_name):
    with open(config_file, 'r') as f:
        full = yaml.safe_load(f)
    return full[node_name]['ros__parameters']

def generate_launch_description():
    target_type_arg = DeclareLaunchArgument(
        'target_type',
        default_value='auto',
        description='Type of target to detect: auto, cube, cylinder, cone'
    )
    target_type = LaunchConfiguration('target_type')

    pkg_path   = get_package_share_directory('grasp_hw')
    config_dir = os.path.join(pkg_path, 'config')

    # Camera Device File
    camera_nodes_file = os.path.join(config_dir, 'camera_nodes.yaml')

    # Calibration Files (rectification/projection)
    left_calib  = 'package://grasp_hw/config/calib/left.yaml'
    right_calib = 'package://grasp_hw/config/calib/right.yaml'

    # --- Camera Nodes ---
    left_cam = Node(
        package='grasp_hw',
        executable='camera_node',
        namespace='left',
        name='camera_node_left',
        parameters=[
            load_params(camera_nodes_file, 'camera_node_left'),
            {
                'camera_info_file': left_calib,
                'frame_id': 'left_optical_frame',
                'topic_name': '/left/camera/image_raw'
            }
        ],
        output='screen'
    )

    right_cam = Node(
        package='grasp_hw',
        executable='camera_node',
        namespace='right',
        name='camera_node_right',
        parameters=[
            load_params(camera_nodes_file, 'camera_node_right'),
            {
                'camera_info_file': right_calib,
                'frame_id': 'right_optical_frame',
                'topic_name': '/right/camera/image_raw'
            }
        ],
        output='screen'
    )

    # --- Image Rectification ---
    left_proc = Node(
        package='image_proc',
        executable='image_proc',
        namespace='left',
        name='image_proc_left',
        remappings=[
            ('image', '/left/camera/image_raw'),
            ('camera_info', '/left/camera_info')
        ],
        output='screen'
    )

    right_proc = Node(
        package='image_proc',
        executable='image_proc',
        namespace='right',
        name='image_proc_right',
        remappings=[
            ('image', '/right/camera/image_raw'),
            ('camera_info', '/right/camera_info')
        ],
        output='screen'
    )

    # --- Disparity Node ---
    disparity = Node(
        package='stereo_image_proc',
        executable='disparity_node',
        name='disparity_node',
        parameters=[{
            'approximate_sync': True,
            'queue_size': 10
        }],
        remappings=[
            ('left/image_rect',  '/left/image_rect'),
            ('right/image_rect', '/right/image_rect'),
            ('left/camera_info', '/left/camera_info'),
            ('right/camera_info','/right/camera_info'),
        ],
        output='screen'
    )

    # --- Point Cloud Node ---
    point_cloud = Node(
        package='stereo_image_proc',
        executable='point_cloud_node',
        name='point_cloud_node',
        remappings=[
            ('left/image_rect',  '/left/image_rect'),
            ('right/image_rect', '/right/image_rect'),
            ('left/camera_info', '/left/camera_info'),
            ('right/camera_info','/right/camera_info'),
        ],
        output='screen'
    )

    # --- Stereo Detector ---
    stereo = Node(
        package='grasp_hw',
        executable='stereo_detector',
        name='stereo_detector_node',
        parameters=[{
            'max_dy_px': 45,
            'z_scale': 1.206,
            'x_off_m': 0.0,
            'y_off_m': -0.03,
            'target_type': target_type  
        }],
        output='screen'
    )

    return LaunchDescription([
        LogInfo(msg="🎥 Starting stereo pipeline (left + right)"),
        target_type_arg,
        left_cam, right_cam,
        left_proc, right_proc,
        disparity, point_cloud,
        stereo,
    ])