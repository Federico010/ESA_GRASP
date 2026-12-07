#!/usr/bin/env python3

# General imports
import numpy as np
import yaml
import os
from ament_index_python.packages import get_package_share_directory

# ROS-related imports
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# TODO: Get parameters from yaml

class AbsoluteEncoder(Node):
    #! ------------------- Initialization -------------------
    def __init__(self):
        # Initialize node 
        super().__init__('absolute_encoder_node')
        self.get_logger().info('Absolute encoder node has started.')

        # Load parameters from absolute_encoder.yaml
        share_dir = os.path.join(get_package_share_directory('grasp_hw'))
        yaml_file_path = os.path.join(share_dir, 'config', 'absolute_encoder.yaml')
        with open(yaml_file_path, 'r') as file:
            params = yaml.safe_load(file)

        # Set parameters
        self.encoder_resolution = params['resolution'] # number of steps per revolution 
        self.noise_stddev = params['uncertainty'] # noise standard deviation
        self.sampling_rate = params['sampling_rate'] # sampling rate in Hz
        
        # Subscribe to joint state topic 
        self.create_subscription(JointState, 'joint_states', self.listener_callback, 10)

        # Initialize encoder readings publisher
        self.publisher = self.create_publisher(JointState, 'absolute_encoder_readings', 10)

        # Create timer for publishing at given rate
        timer_period = 1 / self.sampling_rate 
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Storage for latest joint state
        self.latest_joint_state = None

        self.initial_pos = np.array([-np.pi/2, 2*np.pi/3, -np.pi/6])
        self.offset = None


    #! ------------------ Listener Callback ------------------
    def listener_callback(self, msg):
        raw_pos = np.array(msg.position)

        if self.offset is None:
            self.offset = self.initial_pos - raw_pos
            self.get_logger().info(f'🛠️ Offset iniziale calcolato: {np.round(self.offset, 3)}')

        corrected_pos = raw_pos + self.offset

        # Crea una copia del messaggio con posizione corretta
        corrected_msg = JointState()
        corrected_msg.header = msg.header
        corrected_msg.name = msg.name
        corrected_msg.position = list(corrected_pos)
        corrected_msg.velocity = list(msg.velocity)
        corrected_msg.effort = list(msg.effort)

        self.latest_joint_state = corrected_msg


    #! -------------------- Encoder Model --------------------
    def apply_encoder_model(self, position):
        # Apply quantization and optional noise to simulate encoder readings 
        quantized_position = np.round(position * self.encoder_resolution) / self.encoder_resolution
        
        # Add noise
        quantized_position += np.random.normal(0, self.noise_stddev, size=len(position)) # Gaussian noise

        return quantized_position

    #! -------------------- Timer Callback -------------------
    def timer_callback(self):
        # If joint state has never been published, return []
        if self.latest_joint_state is None:
            return

        # Define JointState msg to publish
        encoder_msg = JointState()
        encoder_msg.header.stamp = self.get_clock().now().to_msg()
        encoder_msg.name = self.latest_joint_state.name
        encoder_msg.position = list(self.apply_encoder_model(np.array(self.latest_joint_state.position)))
        encoder_msg.velocity = list(self.latest_joint_state.velocity)  # Convert to list
        encoder_msg.effort = list(self.latest_joint_state.effort)  # Convert to list

        # Publish readings
        self.publisher.publish(encoder_msg)

# Main code
def main(args=None):
    rclpy.init(args=args)
    node = AbsoluteEncoder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

# Execute node
if __name__ == '__main__':
    main()