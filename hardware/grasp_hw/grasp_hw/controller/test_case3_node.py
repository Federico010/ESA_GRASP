import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore
from geometry_msgs.msg import PointStamped  # type: ignore
from std_msgs.msg import Bool  # type: ignore
import numpy as np
import time
from grasp_hw.controller.platform_control import ReacsaMantisInterface
from grasp_hw.utils.trajectory_utils import TrapezoidalTrajectoryWithViaPoints, DriftCompensatedTrajectory
from grasp_hw.utils.vision_utils import TargetFilter
from grasp_hw.utils.kin_utils import fkin, ikin, transl, normalize_joints
from grasp_hw.utils.data_logger import DataLogger
from grasp_hw.utils.tentacles import TentacleController
from grasp_hw.utils.kin_utils import joint_limits
from grasp_hw.utils.battery import BatteryMonitor


class TC3Controller(Node):
    def __init__(self):
        super().__init__('tc3_controller')

        # ------- PARAMETERS ------- #
        self.drift_active = False  # True if using drift compensation
        
        self.num_joints = 3
        self.tentacles_closed = False
        
        self.stepper_names = ['stepper_1', 'stepper_2', 'stepper_3', 'stepper_ee']
        self.joint_min = np.array([np.deg2rad(-90), np.deg2rad(-112), np.deg2rad(-112)])
        self.joint_max = np.array([np.deg2rad(90), np.deg2rad(112), np.deg2rad(112)])
        
        self.logger = DataLogger(test_case="logs_tc3")
        self.battery_monitor = BatteryMonitor(dt=0.025)  # to log battery data every 0.025s
        small_target = 900.0  # threshold for small target
        big_target = 10000.0  # threshold for big target (--> inf to be disabled)
        self.pressure_threshold = small_target  # THRESHOLD FOR PRESSURE SENSORS TO STOP (in mV)
        self.tentacle_ctrl = TentacleController(self.get_logger(), pressure_threshold=self.pressure_threshold)

        # Read encoder_offset from parameters
        self.declare_parameter("encoder_offset", [0.0, 0.0, 0.0])
        self.encoder_offset = np.array(
            self.get_parameter("encoder_offset").get_parameter_value().double_array_value
        )

        # Control Null Offset
        if np.allclose(self.encoder_offset, [0.0, 0.0, 0.0]):
            self.get_logger().error("❌ Undefined Offset. Run calibration before launching the controller")
        else:
            self.get_logger().info(f"📂 Loaded Offset: {np.round(self.encoder_offset, 3)}")

        # Kinematic Constants
        self.L1, self.L2, self.l3 = 0.4, 0.4, 0.15
        self.delta_camera = 0.082
        self.delta_ee = 0.13
        self.L3 = self.l3 + self.delta_camera + self.delta_ee

        # Manipulator State
        self.encoder_initialized = False
        self.target_received = False
        self.stop_done = False
        self.controller_active = True
        self.pos_act = np.zeros(self.num_joints)
        self.vel_act = np.zeros(self.num_joints)
        self.init_pos = np.zeros(self.num_joints)
        self.pos_target = None
        self.traj = None
        self.traj_duration = 25.0

        # PID Gains
        self.Kp = np.array([4.0, 4.0, 2.5])
        self.Kd = 2 * np.sqrt(self.Kp)
        self.Ki = 0.05 * self.Kp
        self.integral_error = np.zeros(self.num_joints)
        self.integral_limit = 0.2
        self.last_cmd = np.zeros(self.num_joints)
        self.max_cmd_rate = 0.1
        self.a_max_vec = self.max_cmd_rate * np.ones(3)  # max accelerations for trapezoidal trajectory
        self.a_max_cart = self.max_cmd_rate * np.ones(3)  # max accelerations for cartesian coordinates

        # Target Filter (batching and stability)
        n = 10
        std_thresh = 0.02
        self.target_filter = TargetFilter(n=n, std_thresh=std_thresh)

        self.start_time = time.time()  # absolute time since node launch
        self.traj_time = None  # trajectory definition time

        # Initialize REACSA/MANTIS interface
        self.rm = ReacsaMantisInterface(self, self.logger)
        # self.reacsa_rotating = False       # true during rotation
        # self.rotation_in_progress = False  # true if timer active
        # self.rotation_count = 0            # how many rotations done
        # self.max_rotations = 8             # 8x45° = 360°
        # self.last_reacsa_yaw = None
        # self.last_reacsa_time = None
        # self.angular_velocity = 0.0
        # self.rotation_complete_pending = False
        # self.angular_threshold = 0.01  # rad/s (threshold for almost stopped)
        # self.min_rotation_duration = 1.0  # minimum time to avoid false positives
        self.last_detection_check = None
        self.detection_wait_time = 12.0

        # Subscribers
        self.sub_abs = self.create_subscription(
            JointState, '/encoder_data', self.encoder_callback, 10)
        self.sub_target = self.create_subscription(
            PointStamped, '/detected_object_position', self.target_callback, 10)

        # Subscriber for Sensors (pressures + load cells)
        self.sub_sensors = self.create_subscription(
            JointState, '/adc_data', self.sensors_callback, 10)
        
        # Publisher for Motors
        self.pub_stepper = self.create_publisher(JointState, '/stepper_command', 10)

        # Gating Signals Publishers
        self.pub_encoder_ready = self.create_publisher(Bool, '/encoder_ready', 10)
        self.pub_stabilized = self.create_publisher(Bool, '/target_stabilized', 10)

        # Timer Loop
        self.timer = self.create_timer(0.025, self.control_loop)
        self.timer_battery = self.create_timer(0.025, self.log_battery)

    def sensors_callback(self, msg):
        if self.traj is None:
            return

        t = time.time() - self.traj_time
        data = np.array(msg.position)

        # Pressures: [p1–p5] + [p7–p11]
        pressures_left  = data[0:5]   # indices 0–4
        pressures_right = data[6:11]  # indices 6–10
        pressures = np.concatenate([pressures_left, pressures_right])

        # Load cells: p6 and p12
        loads = np.array([data[5], data[11]])
        
        # Update tentacle controller pressures
        self.tentacle_ctrl.update_pressures(pressures)

        # Logs
        self.logger.log_pressure(t, pressures)
        self.logger.log_loadcells(t, loads)
        
    def log_battery(self):
        if self.traj is None:
            return

        t = time.time() - self.traj_time
        power, total_consumption = self.battery_monitor.get_battery_data()

        if power is not None and total_consumption is not None:
            self.logger.log_battery(t, power, total_consumption)

    def encoder_callback(self, msg):
        raw_pos = np.array(msg.position[:self.num_joints])
        self.pos_act = normalize_joints(raw_pos - self.encoder_offset)
        self.vel_act = np.array(msg.velocity[:self.num_joints])
        
        if self.encoder_initialized and self.traj is not None:
            t = time.time() - self.traj_time
            self.logger.log_encoder(t, self.pos_act)

        if not self.encoder_initialized:
            self.init_pos = self.pos_act.copy()
            self.get_logger().info(f"💽 Encoder initialized: {np.round(np.rad2deg(self.init_pos), 3)}°")
            self.encoder_initialized = True
            self.pub_encoder_ready.publish(Bool(data=True))
            self.last_detection_check = time.time()

    def target_callback(self, msg: PointStamped):
        if not self.encoder_initialized:
            return
        
        # if self.reacsa_rotating or self.rotation_in_progress:
        #     return

        if self.target_received:
            return

        # --- STABILITY FILTER ---
        # Add sample to filter
        result = self.target_filter.add_sample(msg.point.x, msg.point.z)
        
        # Log vision data
        x, z = msg.point.x, msg.point.z
        self.logger.log_vision(time.time() - self.start_time, x, 0.0, z)

        # Wait for stable batch
        if result is None:
            self.get_logger().info(f"📥 Collecting samples: {len(self.target_filter._batch)}/{self.target_filter.n}")
            return

        # Received complete batch
        mean_x, mean_z, std_r, accepted = result

        # Check stability
        if not accepted:
            self.get_logger().warn(f"🚫 Target unstable, std={std_r:.3f}")
            return

        # Target Stabilized + Encoder ready
        self.target_received = True
        self.get_logger().info(f"📡 Target stabilized: X̄={mean_x:.3f}, Z̄={mean_z:.3f}")
        self.pub_stabilized.publish(Bool(data=True))
        # --- #

        time.sleep(2.0)

        # Extract target coordinates
        X = -mean_x
        Z = mean_z
        
        # --- INVERSE KINEMATICS + TRAJECTORY GENERATION --- #
        q10 = self.init_pos[0]
        q20 = self.init_pos[1]
        q30 = self.init_pos[2]

        # T_S2B = np.eye(4)
        T_T2W = transl(self.L3, 0, 0)  # transformation from tool to wrist frame

        # Compute current end-effector position
        x_cam, y_cam, _, phi_cam, _, _ = fkin(q10, q20, q30, self.L1, self.L2, self.l3 + self.delta_camera)
        
        # Transformation from camera to base frame
        T_Cam2B = np.array([[np.cos(phi_cam), -np.sin(phi_cam), 0, x_cam],
                            [np.sin(phi_cam), np.cos(phi_cam), 0, y_cam],
                            [0, 0, 1, 0],
                            [0, 0, 0, 1]])
        
        ###########
        # TODO:
        # Based on the positive or negative direction of X in the camera frame, we need to invert the sign of X
        # If X is positive to the right of the camera, then in the following translation we need to consider -X
        # Otherwise, if X is positive to the left of the camera, then we consider +X
        ###########
        
        T_G2Cam = transl(Z, X, 0)  # transformation from goal to camera frame
        T_G2B_pre = T_Cam2B @ T_G2Cam  # transformation from goal to base frame (align to camera axes)
        x_target, y_target = T_G2B_pre[0, 3], T_G2B_pre[1, 3]  # target position in base frame (align to camera axes)
        offset_target = -0.15
        x_target = x_target + offset_target
        
        # Compute angle theta for orientation
        theta = np.arctan2(y_target, x_target)
        # Recompute T_G2B with end-effector orientation aligned to target
        T_G2B = np.array([[np.cos(theta), -np.sin(theta), 0, x_target],
                          [np.sin(theta), np.cos(theta), 0, y_target],
                          [0, 0, 1, 0],
                          [0, 0, 0, 1]])
        
        self.get_logger().info(f"💽 init_pos: {np.round(np.rad2deg(self.init_pos), 3)}")
        self.get_logger().info(f"🎯 Target in base frame: X={x_target:.3f}, Y={y_target:.3f}")
        self.get_logger().info(f"📷 Target in camera frame: X={X:.3f}, Z={Z:.3f}")
        self.get_logger().info(f"🤖 Cam in base frame: x_cam={x_cam:.3f}, y_cam={y_cam:.3f}, phi={np.degrees(phi_cam):.1f}°")
        self.get_logger().info(f"🛠️ T_G2B: \n{T_G2B}")
        self.get_logger().info(f"🛠️ T_Cam2B: \n{T_Cam2B}")
        self.get_logger().info(f"🛠️ T_G2Cam: \n{T_G2Cam}")

        # --- Workspace check --- #
        r = np.sqrt(x_target**2 + y_target**2)
        r_max = self.L1 + self.L2 + self.L3
        r_min = max(0.0, abs(self.L1 - self.L2) - self.L3)

        # if r < r_min or r > r_max:
        #     self.get_logger().error(
        #         f"🚫 Target out of workspace: r={r:.3f} m (allowed [{r_min:.3f}, {r_max:.3f}])"
        #     )
        #     return
        # --- #
        
        q1, q2, q3 = ikin(T_G2B, np.eye(4), T_T2W, self.L1, self.L2, logger=self.get_logger())
        
        self.pos_target = joint_limits(
            q1, q2, q3,
            self.init_pos,
            self.joint_min,
            self.joint_max,
            self.get_logger()
        )

        if self.pos_target is None:
            return
        
        # --- Via Point --- #
        offset_x, offset_y = -0.17, 0.0  # offset from target to via point
        
        theta_vp = np.arctan2(y_target, x_target)
        vp_x = x_target + offset_x - offset_target
        vp_y = y_target + offset_y
        x_vp = np.array([[vp_x], [vp_y], [theta_vp]])
        
        T_G2B_vp = np.array([[np.cos(theta_vp), -np.sin(theta_vp), 0, vp_x],
                        [np.sin(theta_vp), np.cos(theta_vp), 0, vp_y],
                        [0, 0, 1, 0],
                        [0, 0, 0, 1]])
        T_T2W_vp = transl(self.L3, 0, 0)  # transformation from tool to wrist frame
        q1_vp, q2_vp, q3_vp = ikin(T_G2B_vp, np.eye(4), T_T2W_vp, self.L1, self.L2, logger=self.get_logger())
        
        # --- Control via point limits --- #
        self.pos_vp = joint_limits(
            q1_vp, q2_vp, q3_vp,
            self.init_pos,            
            self.joint_min,
            self.joint_max,
            self.get_logger()
        )

        if self.pos_vp is None:
            self.get_logger().error("🚫 Via point out of joint limits! Interrupting trajectory generation.")
            return
        
        self.get_logger().info(f"🤖 Via point valid (joint space): {np.round(np.rad2deg(self.pos_vp), 3)}°")

        vp = np.array([self.pos_vp]).T
        
        if self.drift_active:
            self.traj = DriftCompensatedTrajectory(
                q_in=self.init_pos,
                xee_final=np.array([x_target + 0.3, y_target, theta]),
                td=self.traj_duration, # [(4/5)*self.traj_duration, (1/5)*self.traj_duration],
                a_max_cart=self.a_max_cart,
                # x_vp=x_vp
            )
        else:
            #### ONLY FOR DEBUG WITHOUT DRIFT CORRECTION ####
            self.traj = TrapezoidalTrajectoryWithViaPoints(
                q0_vec=self.init_pos,
                qf_vec=self.pos_target,
                td=[(5/8)*self.traj_duration, (3/8)*self.traj_duration],
                vp=vp,
                a_max=self.a_max_vec
            )
        
        self.traj_time = time.time()
        self.get_logger().info(f"🛤️ Trajectory generated towards {np.round(np.rad2deg(self.pos_target), 3)}°")

    # # --- REACSA ROTATION --- #
    # def reacsa_rotate(self):
    #     # Avoid multiple rotations
    #     if self.reacsa_rotating or self.rotation_in_progress:
    #         return

    #     # If we have completed a full rotation, stop
    #     if self.rotation_count >= self.max_rotations:
    #         self.get_logger().warn("⚠️ No target detected after full rotation (360°). Stopping search.")
    #         # self.rm.maintain_position(True)
    #         self.get_logger().info(
    #             "\n🧭 Search terminated.\n"
    #             "   ➤ No target detected after 360°.\n"
    #             "   ➤ REACSA now maintaining position.\n"
    #             "   ➤ Test Case 3 closed."
    #         )
    #         self.timer.cancel()
    #         self.logger.close()
    #         return

    #     # Start rotation
    #     self.reacsa_rotating = True
    #     self.rotation_in_progress = True
    #     self.rotation_count += 1
    #     self.rotation_complete_pending = False  # reset flag

    #     self.get_logger().info(f"🔄 Start rotation {self.rotation_count}/8 (45°)...")
    #     time.sleep(2.0)
    #     ### TODO: activate in LAB
    #     # self.rm.send_waypoint(dx=0.0, dy=0.0, dth=30.0)
    #     self.rotation_complete_callback() ### TODO: remove in LAB (already in reacsa_callback)

        
    # def rotation_complete_callback(self):
    #     """Called when a rotation is completed."""
    #     self.reacsa_rotating = False
    #     self.rotation_in_progress = False
    #     self.get_logger().info(f"✅ REACSA Rotation completed: ω={self.angular_velocity:.3f} rad/s")

    #     # Reset filter after rotation
    #     self.target_filter._batch.clear()
    #     self.target_filter.batch_ready = False

    #     # Reset target waiting timer after rotation
    #     self.last_detection_check = time.time()
    
    def control_loop(self):
        if not self.encoder_initialized:
            self.get_logger().info("⏳ Waiting for encoder data to initialize...")
            return

        if not self.target_received:
            # # Start counting only after encoder initialization
            # if self.last_detection_check is None:
            #     self.last_detection_check = time.time()

            # elapsed = time.time() - self.last_detection_check

            # if not self.reacsa_rotating and not self.rotation_in_progress:
            #     if elapsed >= self.detection_wait_time:
            #         # If the waiting time has expired, rotate REACSA by 45°
            #         self.get_logger().warn(
            #             f"⏰ No target detected in {self.detection_wait_time}s → rotating by 45°."
            #         )
            #         self.reacsa_rotate()
            #     else:
            #         remaining = self.detection_wait_time - elapsed
            #         self.get_logger().info(f"👁️ Waiting for target... ({remaining:.1f}s remaining)")
            # else:
            #     # REACSA is rotating
            #     self.get_logger().info("🌀 REACSA is rotating... waiting for completion.")
            return
        
        if self.traj is None:
            self.get_logger().info("🛤️ Waiting for trajectory generation...")
            return

        # Relative Time since trajectory initialization
        t = time.time() - self.traj_time
        self.last_t = t
        
        if self.drift_active:
            traj_pos, traj_vel = self.traj.evaluate(t)
        else:
            traj_pos, traj_vel, _ = self.traj.evaluate(t)
        
        err_pos = traj_pos - self.pos_act
        err_vel = traj_vel - self.vel_act
        self.integral_error += err_pos * 0.025
        self.integral_error = np.clip(self.integral_error, -self.integral_limit, self.integral_limit)

        cmd = traj_vel + self.Kp * err_pos + self.Kd * err_vel + self.Ki * self.integral_error
        cmd = np.clip(cmd, -1.2, 1.2)

        delta_cmd = np.clip(cmd - self.last_cmd, -self.max_cmd_rate, self.max_cmd_rate)
        cmd = self.last_cmd + delta_cmd
        self.last_cmd = cmd.copy()
        
        # Publish Command
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.stepper_names
        js.position = [0.0, 0.0, 0.0, 0.0]
        js.velocity = [float(cmd[0]), float(cmd[1]), float(cmd[2]), 0.0]
        js.effort = [0.0, 0.0, 0.0, 0.0]
        self.pub_stepper.publish(js)

        # --- Command Logging ---
        cmd_vels = [cmd[0], cmd[1], cmd[2], 0.0]
        self.logger.log_command(self.last_t, cmd_vels)

        # Log
        self.get_logger().info(f'\n📍 [t = {t:.2f}s] CONTROL STATUS')
        self.get_logger().info(f'  ▶ Current position: {np.round(np.rad2deg(self.pos_act), 3)}')
        self.get_logger().info(f'  🔁 Current velocity:  {np.round(self.vel_act, 4)}')
        self.get_logger().info(f'  👣 Via Point: {np.round(np.rad2deg(self.pos_vp), 3)}')
        self.get_logger().info(f'  🎯 Desired position:     {np.round(np.rad2deg(traj_pos), 3)}')
        self.get_logger().info(f'  ➕ Position error:  {np.round(np.rad2deg(err_pos), 4)}')
        self.get_logger().info(f'  ➖ Velocity error:  {np.round(err_vel, 4)}')
        self.get_logger().info(f'  🛠️ Command:   {np.round(cmd, 3)}')

        # Stop Conditions
        joint_err = np.abs(err_pos) < 0.02
        joint_vel_err = np.abs(err_vel) < 0.02
        if t > self.traj_duration and np.all(joint_err) and np.all(joint_vel_err):
            self.get_logger().info("✅ Arrived at target. Stopping controller.")
            
            # Stop Message
            js_stop = JointState()
            js_stop.header.stamp = self.get_clock().now().to_msg()
            js_stop.name = self.stepper_names
            js_stop.position = [0.0, 0.0, 0.0, 0.0]
            js_stop.velocity = [0.0, 0.0, 0.0, 0.0]
            js_stop.effort = [0.0, 0.0, 0.0, 0.0]
            self.pub_stepper.publish(js_stop)

            self.timer.cancel()

            time.sleep(1.0)
            
            self.start_tentacle_closure()

    def start_tentacle_closure(self):
        self.get_logger().info(f"[{self.last_t:.2f}s] 🔴 Preparing tentacle closure...")
        self.tentacle_start_time = time.time()
        self.tentacle_timer = self.create_timer(0.025, self.tentacle_loop)

    def tentacle_loop(self):
        t_rel = time.time() - self.tentacle_start_time
        ee_cmd = self.tentacle_ctrl.compute_command(t_rel)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.stepper_names
        js.position = [0.0, 0.0, 0.0, 0.0]
        js.velocity = [0.0, 0.0, 0.0, float(ee_cmd)]
        js.effort = [0.0, 0.0, 0.0, 0.0]
        self.pub_stepper.publish(js)

        if self.tentacle_ctrl.tentacles_closed:
            js.header.stamp = self.get_clock().now().to_msg()
            js.velocity = [0.0, 0.0, 0.0, 69.0]
            self.pub_stepper.publish(js)
            
            self.get_logger().info("🐙 Tentacles closed. Keep logging for 15s...")
            self.tentacle_timer.cancel()
            
            # REMAIN ACTIVE for another 15 seconds to log sensors
            end_time = time.time() + 15.0
            while time.time() < end_time:
                # Relaunch the node to allow callbacks for another 15s
                rclpy.spin_once(self, timeout_sec=0.1)

            self.get_logger().info("🧾 Logging terminated after 15s post-tentacle closure.")


def main(args=None):
    rclpy.init(args=args)
    node = TC3Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()