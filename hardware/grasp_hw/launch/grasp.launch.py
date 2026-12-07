from launch import LaunchDescription  # type: ignore
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, ExecuteProcess  # type: ignore
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution  # type: ignore
from launch.conditions import IfCondition  # type: ignore
from launch.launch_description_sources import PythonLaunchDescriptionSource  # type: ignore
from launch_ros.actions import Node  # type: ignore
from ament_index_python.packages import get_package_share_directory  # type: ignore
from pathlib import Path
import os
import yaml
import datetime


def load_encoder_offset():
    yaml_path = os.path.expanduser(
        "~/.grasp/config/encoder_offset.yaml"
    )
    if os.path.exists(yaml_path):
        with open(yaml_path, "r") as f:
            data = yaml.safe_load(f)
        return data.get("offset", [0.0, 0.0, 0.0])
    return [0.0, 0.0, 0.0]

def get_rosbag_directory(test_case: str):
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    base_dir = Path(os.path.expanduser('~/grasp_ws/real/video_logs'))
    test_case = LaunchConfiguration('test_case')
    run_dir = base_dir / Path(test_case) / f"run_{timestamp}"
    run_dir.mkdir(parents=True, exist_ok=True)
    return str(run_dir)

def generate_launch_description():
    # Argument for selecting the test case
    test_case_arg = DeclareLaunchArgument(
        "test_case",
        default_value="1",
        description="ID of test case to execute (1, 2, 2_1, 3, 4)",
    )
    test_case = LaunchConfiguration("test_case")

    # Paths
    pkg_path = get_package_share_directory("grasp_hw")
    config_path = os.path.join(pkg_path, "config")
    camera_launch = os.path.join(pkg_path, "launch", "stereo_cameras.launch.py")

    # Encoder offset
    encoder_offset = load_encoder_offset()

    # Micro-ROS Agent
    microros_agent = Node(
        package="micro_ros_agent",
        executable="micro_ros_agent",
        name="micro_ros_agent_udp4",
        arguments=["udp4", "--port", "8888"],
        ### TODO: MICROROS AGENT SERIAL CONFIGURATION
        # name="micro_ros_agent_serial",
        # arguments=["serial", "--dev", "/dev/serial0", "-v6"],
        output="screen",
    )

    # Nodes for the various test cases
    test_case_nodes = [
        Node(
            package="grasp_hw",
            executable="test_case1_node",
            name="test_case_controller",
            output="screen",
            parameters=[{"encoder_offset": encoder_offset}],
            condition=IfCondition(PythonExpression(["'", test_case, "' == '1'"]))

        ),
        
        Node(
            package="grasp_hw",
            executable="test_case2_node",
            name="test_case_controller",
            output="screen",
            parameters=[
                {"encoder_offset": encoder_offset},
                {"compensate_drift": True},
            ],
            condition=IfCondition(PythonExpression(["'", test_case, "' == '2'"]))
        ),

        Node(
            package="grasp_hw",
            executable="test_case2_node",
            name="test_case_controller",
            output="screen",
            parameters=[
                {"encoder_offset": encoder_offset},
                {"compensate_drift": False},
            ],
            condition=IfCondition(PythonExpression(["'", test_case, "' == '2_1'"]))
        ),

        Node(
            package="grasp_hw",
            executable="test_case3_node",
            name="test_case_controller",
            output="screen",
            parameters=[{"encoder_offset": encoder_offset}],
            condition=IfCondition(PythonExpression(["'", test_case, "' == '3'"]))
        ),
        
        Node(
            package="grasp_hw",
            executable="test_case4_node",
            name="test_case_controller",
            output="screen",
            parameters=[{"encoder_offset": encoder_offset}],
            condition=IfCondition(PythonExpression(["'", test_case, "' == '4'"])),
        ),
    ]

    # Detection pipeline (only for TC3 and TC4)
    detection_group_tc3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        condition=IfCondition(PythonExpression(["'", test_case, "' == '3'"]))
    )

    detection_group_tc4 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        condition=IfCondition(PythonExpression(["'", test_case, "' == '4'"]))
    )
    
    # RosBag Node to record stereo images (only for TC3 and TC4)
    rosbag_directory = PathJoinSubstitution([
        str(os.path.expanduser('~/grasp_ws/real/video_logs')),
        LaunchConfiguration('test_case'),
        'run_' + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    ])

    LogInfo(msg=f"Creating ROS-BAG in directory: {rosbag_directory}")

    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '/left/camera/image_raw',
            '/right/camera/image_raw',
            '--output', rosbag_directory
        ],
        name='rosbag_record',
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", test_case, "' == '3' or '", test_case, "' == '4'"])
        ),
    )

    return LaunchDescription([
        test_case_arg,
        LogInfo(msg=["🚀 Starting Test Case: ", test_case]),
        microros_agent,
        *test_case_nodes,
        detection_group_tc3,
        detection_group_tc4,
        rosbag_record,
    ])