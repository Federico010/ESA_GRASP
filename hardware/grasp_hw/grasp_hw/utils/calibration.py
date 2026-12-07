import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore
import numpy as np
from pathlib import Path
import time
import yaml
import os
from grasp_hw.utils.kin_utils import normalize_joints


class Calibration():
    def __init__(self, node: Node):
        self.node = node
        self.num_joints = 3
        self.calib_pos = np.array([0.0, 0.0, 0.0])  # known calibration position (rad)
        self.encoder_initialized = False
        self.init_pos = None
        self.start_time = None
        self.n_samples = 10
        self.std_thresh = 0.02  # rad
        self.samples = []

        # Absolute path to the config folder of the package
        workspace_root = Path.home() / ".grasp"
        self.yaml_file = os.path.join(workspace_root, "config", "encoder_offset.yaml")

        self.node.get_logger().info(f"🗂️ Calibration file: {self.yaml_file}")

        # Subscription to the encoder topic
        self.pos_sub = self.node.create_subscription(
            JointState,
            '/encoder_data',
            self.initialize_encoder,
            10
        )

        self.node.get_logger().info('⏳ Waiting for encoder data to initialize...')

    def save_offset(self, offset: np.ndarray):
        """Saves the offset in config/encoder_offset.yaml (overwriting if it exists)."""
        os.makedirs(os.path.dirname(self.yaml_file), exist_ok=True)
        data = {"offset": offset.tolist()}
        with open(self.yaml_file, "w") as f:
            yaml.dump(data, f)
        self.node.get_logger().info(
            f"💾 Offset saved to {self.yaml_file}: {np.round(offset, 3)}"
        )

    def initialize_encoder(self, msg: JointState):
        if not self.encoder_initialized:
            raw_pos = np.array(msg.position[:self.num_joints])
            
            self.samples.append(raw_pos)

            if len(self.samples) < self.n_samples:
                self.node.get_logger().info(f"📥 Collecting encoder samples: {len(self.samples)}/{self.n_samples}")
                return

            # Analyze samples
            batch = np.vstack(self.samples)  # shape (n samples, num joints)
            mean_pos = np.mean(batch, axis=0)
            std_pos = np.std(batch, axis=0)

            if np.any(std_pos > self.std_thresh):
                self.node.get_logger().warn(
                    f"🚫 Unstable samples (std={np.round(std_pos, 4)} rad). "
                    f"Repeating collection..."
                )
                self.samples.clear()
                return
            
            # Compute offset and initialize
            self.encoder_offset = mean_pos - self.calib_pos
            self.init_pos = normalize_joints(mean_pos - self.encoder_offset)
            self.encoder_initialized = True
            self.start_time = time.time()

            # Save YAML file
            self.save_offset(self.encoder_offset)

            self.node.get_logger().info(
                f"🧭 Encoder calibrated. Offset = {np.round(self.encoder_offset, 3)}"
            )

            # Close node after 1 second
            self.node.create_timer(1.0, lambda: self.shutdown())

    def shutdown(self):
        self.node.get_logger().info("✅ Calibration completed, shutting down node.")
        self.node.destroy_node()
        rclpy.shutdown()


def main():
    rclpy.init()
    node = rclpy.create_node('calibration_node')
    calib = Calibration(node)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()