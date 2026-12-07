import rclpy  # type: ignore
from std_srvs.srv import SetBool  # type: ignore
from sensor_msgs.msg import Joy  # type: ignore
from geometry_msgs.msg import PoseStamped  # type: ignore
from visualization_msgs.msg import MarkerArray  # type: ignore
from visualization_msgs.msg import Marker  # type: ignore
from scipy.spatial.transform import Rotation as R
import time
import numpy as np


class ReacsaMantisInterface:
    def __init__(self, node, logger):
        """
        Interface for controlling and logging REACSA and MANTIS.
        :param node: ROS2 node (instance of rclpy.node.Node)
        :param logger: instance of DataLogger for logging data
        """
        self.node = node
        self.logger = logger
        self.start_time = time.time()

        # --- Service clients ---
        self.cli_reacsa_float = node.create_client(SetBool, "/reacsa/set_solenoid_valve_state")
        self.cli_mantis_float = node.create_client(SetBool, "/mantis/set_solenoid_valve_state")

        # --- Publishers ---
        self.pub_reacsa_joy = node.create_publisher(Joy, "/reacsa/joy", 10)
        self.pub_waypoints = node.create_publisher(MarkerArray, "/visual/marker/trajectory_waypoints", 10)

    # ---------- High-level REACSA commands ----------
    def set_reacsa_floating(self, enable: bool = True):
        """Command to set REACSA floating state."""
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        # 14 = float, 15 = NO float
        joy_msg.buttons[14 if enable else 15] = 1
        
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
        
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info(f"📤 REACSA floating {'enabled' if enable else 'disabled'}.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_release)

    def maintain_position(self, enable: bool = True):
        """Command to maintain or release position for REACSA."""
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        # 6 = maintain, 8 = ESC
        joy_msg.buttons[6 if enable else 8] = 1
        
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)

        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info(f"📤 REACSA maintain position {'enabled' if enable else 'disabled'}.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
        
        self.pub_reacsa_joy.publish(joy_release)
            
    def rotate_reacsa(self, ccw: bool = True):
        """Command to rotate REACSA by 90° CW/CCW."""
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        # 0 = ccw, 2 = cw
        joy_msg.buttons[0 if ccw else 2] = 1
        
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)

        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info(f"📤 REACSA rotate {'CCW' if ccw else 'CW'} command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_reacsa(self, direction: str = "x+"):
        """
        Command to move REACSA along X or Y axis.
        direction: 'x+' (forward), 'x-' (backward), 'y+' (left), 'y-' (right)
        value: magnitude of the command (usually between -1.0 and 1.0)
        """
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30

        # Assign value to the correct axis
        if direction == "x+":
            joy_msg.axes[4] = 1.0
        elif direction == "x-":
            joy_msg.axes[4] = -1.0
        elif direction == "y+": # long side of the lab
            joy_msg.axes[5] = 1.0
        elif direction == "y-":
            joy_msg.axes[5] = -1.0
        else:
            self.node.get_logger().warn(f"❗ Unrecognized Direction: {direction}")
            return

        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)

        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info(f"📤 REACSA movement in {direction} direction with magnitude {1.0:.2f}")

        time.sleep(0.1)
        
        # Release command
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
        
        self.pub_reacsa_joy.publish(joy_release)
        
    def add_point(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[1] = 1  # button 1 = add point
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA add point command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)
        
    def enter_command(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.buttons[9] = 1  # button 9 = enter command
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA enter command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_up(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[3] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA move_up command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_down(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[3] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA move_down command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def move_left(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[2] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA move_left command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)
        
    def move_right(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[2] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA move_right command sent.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def ccw(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[0] = 1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA rotate CCW.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def cw(self):
        joy_msg = Joy()
        joy_msg.header.stamp = self.node.get_clock().now().to_msg()
        joy_msg.axes = [0.0] * 6
        joy_msg.buttons = [0] * 30
        joy_msg.axes[0] = -1  
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        self.pub_reacsa_joy.publish(joy_msg)
        self.node.get_logger().info("📤 REACSA rotate CW.")
        
        time.sleep(0.2)
        
        while self.pub_reacsa_joy.get_subscription_count() < 1:
            time.sleep(0.1)
            
        joy_release = Joy()
        joy_release.header.stamp = self.node.get_clock().now().to_msg()
        joy_release.axes = [0.0] * 6
        joy_release.buttons = [0] * 30
        
        self.pub_reacsa_joy.publish(joy_release)

    def set_waypoint(self, dx=1.0, dy=1.0, dth=30.0):
        """
        dx (float): desired displacement along x-axis [meters]. Positive = right, negative = left.
        dy (float): desired displacement along y-axis [meters]. Positive = up, negative = down.
        dth (float): desired angle rotation around z-axis [degrees]. Positive = CCW, negative = CW.
        step_size (float): movement per command [meters]. Default is 0.20 m.
        angle_size (float): rotation per command [degrees]. Default is 10.0°.
        """
        step_size=0.20
        angle_size=10.0
        # Convert desired displacement into number of steps
        n_steps_x = int(abs(dx) / step_size)
        n_steps_y = int(abs(dy) / step_size)
        n_steps_th = int(abs(dth) / angle_size)

        self.node.get_logger().info(f"🏁 Moving waypoint: dx={dx:.2f} m, dy={dy:.2f} m , dth={dth:.2f}°, "f"({n_steps_x}x, {n_steps_y}y steps).")

        for _ in range(n_steps_y):
            if dy > 0:
                self.move_up()
            elif dy < 0:
                self.move_down()
            time.sleep(0.2)  

        for _ in range(n_steps_x):
            if dx > 0:
                self.move_right()
            elif dx < 0:
                self.move_left()
            time.sleep(0.2)
        
        for _ in range(n_steps_th):
            if dth > 0:
                self.ccw()
            elif dth < 0:
                self.cw()
            time.sleep(0.2)

    def send_waypoint(self, dx=1.0, dy=1.0, dth=30.0):
        """Send a waypoint/target for REACSA."""
        self.set_waypoint(dx, dy, dth)
        time.sleep(0.2)
        self.add_point()
        time.sleep(0.5)
        self.maintain_position(False)
        time.sleep(0.2)
        self.enter_command()
        self.node.get_logger().info("✅ Waypoint move completed.")

    def reacsa_angle_rotate(self, reacsa_pose: PoseStamped, angle_deg: float = 45.0, ccw: bool = True):
        """Rotates REACSA by a specified angle around Z, maintaining position."""
        if reacsa_pose is None:
            self.node.get_logger().warn("⚠️ No REACSA pose available, impossible to rotate.")
            return

        # Rotation parameters
        angle_rad = np.radians(-angle_deg if ccw else angle_deg)

        # Extract current pose
        pose = reacsa_pose.pose
        qx, qy, qz, qw = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w

        # Quaternion → Euler
        r = R.from_quat([qx, qy, qz, qw])
        roll, pitch, yaw = r.as_euler('xyz')
        print(f"roll: {roll}, pitch: {pitch}, yaw: {yaw}")

        # Apply rotation around Z
        new_yaw = yaw + angle_rad
        print(f"roll: {roll}, pitch: {pitch}, new_yaw: {new_yaw}")
        q_new = R.from_euler('xyz', [roll, pitch, new_yaw]).as_quat()

        # Build new Marker
        marker = Marker()
        marker.header.frame_id = "world"
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = pose.position
        marker.pose.orientation.x = q_new[0]
        marker.pose.orientation.y = q_new[1]
        marker.pose.orientation.z = q_new[2]
        marker.pose.orientation.w = q_new[3]
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1
        
        ### TODO: check color
        marker.color.a = 1.0
        marker.color.g = 1.0

        ma_rot = MarkerArray(markers=[marker])
        self.send_waypoint(ma_rot)
        
    def reacsa_move_to_mantis(self, mantis_pose: PoseStamped, offset: float = 1.50):
        """
        Command to move REACSA towards the position of MANTIS minus an offset (default 1.50 m along the X-axis).
        Uses a MarkerArray as a waypoint.
        """
        # --- Extract position and orientation of MANTIS ---
        p = mantis_pose.pose.position
        q = mantis_pose.pose.orientation

        # --- Orientation conversion ---
        r = R.from_quat([q.x, q.y, q.z, q.w])
        R_mat = r.as_matrix()

        # --- Calculate target position ---
        # offset along the X-axis of the MANTIS frame (i.e. "forward" direction)
        offset_vec = np.array([-offset, 0.0, 0.0])  # negative = before MANTIS
        pos_mantis = np.array([p.x, p.y, p.z])
        pos_target = pos_mantis + R_mat @ offset_vec

        # --- Create marker for waypoint ---
        marker = Marker()
        marker.header.frame_id = "world"
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(pos_target[0])
        marker.pose.position.y = float(pos_target[1])
        marker.pose.position.z = float(pos_target[2])

        # Keep same orientation as MANTIS (for alignment)
        marker.pose.orientation = q

        marker.scale.x = marker.scale.y = marker.scale.z = 0.2
        ### TODO: check color
        marker.color.a = 1.0
        # marker.color.b = 1.0  # blue color = movement
        marker.color.g = 1.0

        # --- Publish as MarkerArray ---
        ma = MarkerArray(markers=[marker])
        self.send_waypoint(ma)

        # --- Log ---
        self.node.get_logger().info(
            f"🚀 REACSA moving toward MANTIS position: "
            f"target=({pos_target[0]:.2f}, {pos_target[1]:.2f}, {pos_target[2]:.2f}) "
            f"offset={offset:.2f} m"
        )

    @staticmethod
    def compute_reacsa_angular_velocity(msg, last_yaw, last_time, threshold=0.01, min_dt=1.0):
        """Computes yaw and angular velocity around Z for REACSA."""
        q = msg.pose.orientation
        r = R.from_quat([q.x, q.y, q.z, q.w])
        roll, pitch, yaw = r.as_euler('xyz')

        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        angular_velocity = 0.0
        rotation_complete = False

        if last_time is not None:
            dt = now - last_time
            if dt > 0:
                dyaw = np.unwrap([last_yaw, yaw])[1] - np.unwrap([last_yaw, yaw])[0]
                angular_velocity = abs(dyaw / dt)
                if angular_velocity < threshold and dt > min_dt:
                    rotation_complete = True

        return yaw, now, angular_velocity, rotation_complete