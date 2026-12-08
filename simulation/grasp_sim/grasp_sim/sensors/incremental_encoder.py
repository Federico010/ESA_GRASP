#!/usr/bin/env python3
import numpy as np
import yaml
import os
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class IncrementalEncoder(Node):
    def __init__(self):
        super().__init__('incremental_encoder_node')
        self.get_logger().info('Incremental encoder node has started.')

        # Load parameters from absolute_encoder.yaml
        share_dir = os.path.join(get_package_share_directory('grasp_sim'))
        yaml_file_path = os.path.join(share_dir, 'config', 'incremental_encoder.yaml')
        with open(yaml_file_path, 'r') as file:
            params = yaml.safe_load(file)

        # Set parameters
        self.encoder_resolution = params['resolution']
        self.noise_stddev = params['uncertainty']
        self.sampling_rate = params['sampling_rate']

        self.create_subscription(JointState, 'joint_states', self.listener_callback, 10)

        self.publisher = self.create_publisher(JointState, 'incremental_encoder_readings', 10)

        timer_period = 1 / self.sampling_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Storage for latest joint state
        self.latest_joint_state = None
        self.previous_position = 0.0

    # ------------------ Listener Callback ------------------
    def listener_callback(self, msg):
        self.latest_joint_state = msg

    # -------------------- Encoder Model --------------------
    def apply_encoder_model(self, delta_angle):
        # Apply quantization and optional noise to simulate encoder readings 
        quantized_delta_angle = np.round(delta_angle * self.encoder_resolution) / self.encoder_resolution
        
        # Add noise
        quantized_delta_angle += np.random.normal(0, self.noise_stddev, size=len(delta_angle)) # Gaussian noise

        return quantized_delta_angle

    # -------------------- Timer Callback -------------------
    def timer_callback(self):
        if self.latest_joint_state is None:
            return
        
        # If it's the first update, store the position and return
        if self.previous_position is None:
            self.previous_position = np.array(self.latest_joint_state.position)
            return

        # Compute incremental change in position (Δθ)
        delta_position = np.array(self.latest_joint_state.position) - self.previous_position

        # Apply encoder model (quantization + noise)
        incremental_reading = self.apply_encoder_model(delta_position)

        encoder_msg = JointState()
        encoder_msg.header.stamp = self.get_clock().now().to_msg()
        encoder_msg.name = self.latest_joint_state.name
        encoder_msg.position = list(incremental_reading)  # Incremental readings
        encoder_msg.velocity = list(self.latest_joint_state.velocity)  # Keep original velocity
        encoder_msg.effort = list(self.latest_joint_state.effort)  # Keep original effort

        self.publisher.publish(encoder_msg)

        self.previous_position = np.array(self.latest_joint_state.position)

def main(args=None):
    rclpy.init(args=args)
    node = IncrementalEncoder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():   # errors after Ctrl-C / launch shutdown are expected: exit quietly
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()