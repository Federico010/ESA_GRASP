import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore
import time


class TentacleOpenNode(Node):
    def __init__(self):
        super().__init__('tentacle_open_node')

        self.pub_stepper = self.create_publisher(JointState, '/stepper_command', 10)
        self.stepper_names = ['stepper_1', 'stepper_2', 'stepper_3', 'stepper_ee']
        self.esp_initialized = False
        
        self.sub_abs = self.create_subscription(
            JointState, '/encoder_data', self.esp32_callback, 10)

        self.timer = self.create_timer(0.025, self.open_loop)

        # Opening parameters
        self.open_velocity = 1.0
        self.duration = 6.8  # opening duration (seconds)
        self.start_time = None

    def esp32_callback(self, msg):
        if not self.esp_initialized:
            self.esp_initialized = True
            self.get_logger().info("✅ ESP32 Initialized, starting tentacle opening.")
            self.start_time = time.time()

    def open_loop(self):
        if not self.esp_initialized:
            self.get_logger().info("🔄 Initializing ESP32, please wait...")
            return

        t = time.time() - self.start_time
        self.get_logger().info(f"T: {t:.2f} 🟢 Opening tentacles...")

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.stepper_names
        js.position = [0.0, 0.0, 0.0, 0.0]
        js.velocity = [0.0, 0.0, 0.0, float(self.open_velocity)]
        js.effort = [0.0, 0.0, 0.0, 0.0]

        self.pub_stepper.publish(js)

        if t >= self.duration:
            for _ in range(5):
                js_stop = JointState()
                js_stop.header.stamp = self.get_clock().now().to_msg()
                js_stop.name = self.stepper_names
                js_stop.velocity = [0.0, 0.0, 0.0, 0.0]
                self.pub_stepper.publish(js_stop)
                time.sleep(0.05)
                
            self.get_logger().info(f"T: {t:.2f} 🛑 Opening completed, stopping tentacles.")
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = TentacleOpenNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()