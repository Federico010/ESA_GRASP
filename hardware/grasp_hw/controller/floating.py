import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from std_srvs.srv import SetBool  # type: ignore


class FloatingNode(Node):
    def __init__(self):
        super().__init__('floating_node')

        # --- Service clients ---
        self.cli_reacsa_float = self.create_client(SetBool, "/reacsa/set_solenoid_valve_state")
        self.cli_mantis_float = self.create_client(SetBool, "/mantis/set_solenoid_valve_state")

    def set_reacsa_floating(self, enable):
        while not self.cli_reacsa_float.wait_for_service(timeout_sec=3.0):
            self.get_logger().info('REACSA service not available, waiting again...')
        self.req = SetBool.Request()
        self.req.data = enable
        return self.cli_reacsa_float.call_async(self.req)

    def set_mantis_floating(self, enable):
        while not self.cli_mantis_float.wait_for_service(timeout_sec=3.0):
            self.get_logger().info('MANTIS service not available, waiting again...')
        self.req = SetBool.Request()
        self.req.data = enable
        return self.cli_mantis_float.call_async(self.req)

def main():
    rclpy.init()
    floating_node = FloatingNode()
    future_reacsa = floating_node.set_reacsa_floating(False)
    future_mantis = floating_node.set_mantis_floating(False)
    rclpy.spin_until_future_complete(floating_node, future_reacsa)
    rclpy.spin_until_future_complete(floating_node, future_mantis)
    response_reacsa = future_reacsa.result()
    response_mantis = future_mantis.result()
    floating_node.get_logger().info("REACSA and MANTIS set to Floating Mode")
    floating_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()