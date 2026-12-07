import os
from launch import LaunchDescription  # type: ignore
from launch_ros.substitutions import FindPackageShare  # type: ignore
from launch_ros.actions import Node  # type: ignore
import yaml  


# ---------------- LAUNCH DESCRIPTION ----------------
def generate_launch_description():
    pkg_share = FindPackageShare('grasp_hw')

    # Load YAML file for encoder offset
    yaml_file = os.path.expanduser("~/.grasp/config/encoder_offset.yaml")

    # Default offset = [0,0,0]
    encoder_offset = [0.0, 0.0, 0.0]
    if os.path.exists(yaml_file):
        with open(yaml_file, "r") as f:
            data = yaml.safe_load(f)
        if "offset" in data:
            encoder_offset = data["offset"]

    #! ----------------------- Activate Controllers -----------------------
    pid_controller_real = Node(
        package='grasp_hw',
        executable='pid_controller',
        name='pid_controller',
        output='screen',
        parameters=[
            {'Kp': 5.0, 'Kd': 0.1},
            {'encoder_offset': encoder_offset}
        ]
    )

    microros_agent_node = Node(
    package='micro_ros_agent',
    executable='micro_ros_agent',
    name='micro_ros_agent_udp4',
    arguments=['udp4', '--port', '8888'],
    ### TODO: MICROROS AGENT SERIAL CONFIGURATION
    # name="micro_ros_agent_serial",
    # arguments=["serial", "--dev", "/dev/serial0", "-v6"],
    output='screen'
    )

    return LaunchDescription([
        pid_controller_real,
        microros_agent_node 
    ])