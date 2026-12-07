from launch import LaunchDescription  # type: ignore
from launch_ros.actions import Node  # type: ignore
from launch_ros.substitutions import FindPackageShare  # type: ignore


def generate_launch_description():
    pkg_share = FindPackageShare('grasp_hw')

    # Starts micro-ROS agent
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

    # Starts the calibration node
    calibration_node = Node(
        package='grasp_hw',
        executable='calibration_node',
        name='calibration_node',
        output='screen'
    )

    return LaunchDescription([
        calibration_node,
        microros_agent_node
    ])