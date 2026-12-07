import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from geometry_msgs.msg import PoseStamped  # type: ignore
from sensor_msgs.msg import Joy  # type: ignore
from grasp_hw.utils.data_logger import DataLogger
import numpy as np
import time
import threading
import datetime
from grasp_hw.controller.ros_api import activate
from grasp_hw.utils.kin_utils import normalize_angle


class PlatformControlLogger(Node):
    def __init__(self):
        super().__init__('platform_control_logger_node')
        self.get_logger().info("🛰️ Platform Control + Logging Node started.")

        # === Mode Parameter ===
        self.declare_parameter("mode", "both")  # "both" is standard
        self.mode = self.get_parameter("mode").value

        # === Setup logging ===
        if self.mode == "both":
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.test_case = input("📁 Enter test case name: ").strip() or f"{timestamp}"
            self.logger = DataLogger(test_case=f"logs_plat_tc{self.test_case}")

            self.sub_reacsa = self.create_subscription(
                PoseStamped, '/reacsa/pose', self.reacsa_callback, 10)
            self.sub_mantis = self.create_subscription(
                PoseStamped, '/mantis/pose', self.mantis_callback, 10)
            self.get_logger().info("📜 Logging subscriptions active for REACSA and MANTIS.")
            self.start_time = time.time()
        else:
            self.logger = None

        # === Setup control ===
        self._warned_no_subs = False
        self.pub_reacsa_joy = self.create_publisher(Joy, '/reacsa/joy', 10)
        self.get_logger().info("🕹️ REACSA control publisher ready.")

        # === Start interactive mode ===
        self.get_logger().info("💬 Interactive mode active — commands: ron/roff/mon/moff/con/coff/go/m/esc/pull/push/down/q")
        self.interactive_loop()


    # --- Logging Callbacks ---
    def reacsa_callback(self, msg):
        self.reacsa_pose = msg.pose
        if self.logger.should_log("reacsa", 0.025):
            t = time.time() - self.start_time
            p = msg.pose.position
            q = msg.pose.orientation
            self.logger.log_reacsa(t, [p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def mantis_callback(self, msg):
        self.mantis_pose = msg.pose
        if self.logger.should_log("mantis", 0.025):
            t = time.time() - self.start_time
            p = msg.pose.position
            q = msg.pose.orientation
            self.logger.log_mantis(t, [p.x, p.y, p.z, q.x, q.y, q.z, q.w])


    # --- REACSA Control Commands ---
    def maintain_position(self, enable: bool = True):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[6 if enable else 8] = 1

        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            if not hasattr(self, "_warned_no_subs") or not self._warned_no_subs:
                self.get_logger().warn("⚠️ Waiting for REACSA Joy subscriber...")
                self._warned_no_subs = True
            time.sleep(0.1)
        self._warned_no_subs = False

        time.sleep(0.2)

        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info(f"📤 maintain_position {'ENABLED' if enable else 'DISABLED'}")

    def right_arrow(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[26] = 1

        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            if not hasattr(self, "_warned_no_subs") or not self._warned_no_subs:
                self.get_logger().warn("⚠️ Waiting for REACSA Joy subscriber...")
                self._warned_no_subs = True
            time.sleep(0.1)
        self._warned_no_subs = False

        time.sleep(0.2)

        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info(f"📤 Pull Maneuver Triggered")

    def left_arrow(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[27] = 1

        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            if not hasattr(self, "_warned_no_subs") or not self._warned_no_subs:
                self.get_logger().warn("⚠️ Waiting for REACSA Joy subscriber...")
                self._warned_no_subs = True
            time.sleep(0.1)
        self._warned_no_subs = False

        time.sleep(0.2)

        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info(f"📤 Push Maneuver Triggered")

    def move_up(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[3] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA move_up command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_down(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[3] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA move_down command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_left(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[2] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA move_left command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)
        
    def move_right(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[2] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA move_right command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def ccw(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[0] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA rotate CCW.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def cw(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[0] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA rotate CW.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def enter_command(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[9] = 1  # button 9 = enter command
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA enter command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)
    
    def esc_command(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[8] = 1  # button 8 = esc command
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA esc command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def add_point(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[1] = 1  # button 1 = add point
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.get_logger().info("📤 REACSA add point command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def go_to_mantis_offset(self, offset=1.80):
        """
        Moves REACSA to the position of MANTIS minus a specified offset (default -1.80 on X).
        Uses incremental Joy commands.
        """
        # Check if we have received both poses
        if not hasattr(self, "mantis_pose") or not hasattr(self, "reacsa_pose"):
            self.get_logger().warn("⚠️ Pose not yet received from /mantis/pose or /reacsa/pose.")
            return

        # Extract positions
        mx, my = self.mantis_pose.position.x, self.mantis_pose.position.y
        rx, ry = self.reacsa_pose.position.x, self.reacsa_pose.position.y

        # Calculate direction vector from REACSA to MANTIS
        v = [mx - rx, my - ry]
        vers = v / np.linalg.norm(v)

        # Calculate target
        target_x = rx + v[0] - vers[0] * offset  # move on x by offset in versor direction
        target_y = ry + v[1] - vers[1] * offset  # move on y by offset in versor direction
        theta = np.arctan2(my - target_y, mx - target_x) + np.pi  # face MANTIS
        theta_target = normalize_angle(theta)

        self.get_logger().info(f"🎯 Target waypoint: x={target_x:.3f}, y={target_y:.3f}, theta={np.rad2deg(theta_target):.3f}")

        # Calculate differences
        dx = target_x
        dy = target_y
        dth = np.rad2deg(theta_target)

        step_size = 0.20  # each Joy command moves 20 cm
        angle_step = 10.0  # each Joy command rotates 10 degrees
        steps_x = int(abs(dx) / step_size)
        steps_y = int(abs(dy) / step_size)
        steps_th = int(abs(dth) / angle_step)

        # Direction
        move_x = self.move_right if dx > 0 else self.move_left
        move_y = self.move_up if dy > 0 else self.move_down
        rotate = self.ccw if dth > 0 else self.cw

        self.get_logger().info(f"🚀 Moving on X for {steps_x} steps, on Y for {steps_y} steps")

        # Movement on X
        for _ in range(steps_x):
            move_x()
            time.sleep(0.4)

        # Movement on Y
        for _ in range(steps_y):
            move_y()
            time.sleep(0.4)

        # Rotation
        for _ in range(steps_th):
            rotate()
            time.sleep(0.4)

        self.add_point()
        time.sleep(0.5)
        self.maintain_position(False)
        time.sleep(0.2)
        self.enter_command()

        self.get_logger().info("✅ Waypoint reached (approximately).")


    # --- Interactive Loop ---
    def interactive_loop(self):
        def loop():
            while rclpy.ok():
                cmd = input("> ").strip().lower()

                # REACSA on
                if cmd in ("ron", "enable"): 
                    try: 
                        activate("reacsa", "on")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # REACSA off
                elif cmd in ("roff", "disable"): 
                    try: 
                        activate("reacsa", "off")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # MANTIS on
                elif cmd in ("mon", "enable"):
                    try:
                        activate("mantis", "on")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # MANTIS off
                elif cmd in ("moff", "disable"):
                    try:
                        activate("mantis", "off")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # CAMERA REC on
                elif cmd in ("con", "enable"):
                    try:
                        activate("vicon", "on", test_case=f"{self.test_case}" if hasattr(self, "test_case") else "")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # CAMERA REC off
                elif cmd in ("coff", "enable"):
                    try:
                        activate("vicon", "off")
                    except Exception as e:
                        self.get_logger().warning(f"⚠️ API not active: {e}")

                # Maintain Position on
                elif cmd in ("m", "enable"): self.maintain_position(True)

                # Maintain Position off
                elif cmd in ("esc", "disable"): self.maintain_position(False)

                # Go to MANTIS offset
                elif cmd in ("go", "g"): self.go_to_mantis_offset()

                # Move Down (Pull Maneuver)
                elif cmd in ("pull", "move"): self.right_arrow()

                # Move Up (Push Maneuver)
                elif cmd in ("push", "move"): self.left_arrow()

                # Move Down (Pull Maneuver) - OLD
                elif cmd in ("down", "move"): self.move_down()

                # Quit
                elif cmd == "q":
                    self.get_logger().info("👋 Exiting interactive mode.")
                    rclpy.shutdown()
                    break

                # Unknown Command
                else:
                    print("⚠️ Commands: ron/roff/mon/moff/con/coff/go/m/esc/pull/push/down/q")

        threading.Thread(target=loop, daemon=True).start()

    def shutdown(self):
        if self.mode == "both":
            self.logger.close()
        self.get_logger().info("🛑 Node shutting down.")
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PlatformControlLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()