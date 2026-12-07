import threading
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore
from grasp_hw.controller.platform_control import ReacsaMantisInterface
import numpy as np
import time
from grasp_hw.utils.data_logger import DataLogger
from grasp_hw.utils.tentacles import TentacleController
from grasp_hw.utils.battery import BatteryMonitor


class TC1Controller(Node):
    def __init__(self):
        super().__init__('tc1_controller')

        # Parameters
        self.num_joints = 3
        self.stepper_names = ['stepper_1', 'stepper_2', 'stepper_3', 'stepper_ee']
        
        # Encoder State
        self.encoder_initialized = False
        small_target = 900.0  # threshold for small target
        big_target = 300.0  # threshold for big target
        self.pressure_threshold = small_target  # THRESHOLD FOR PRESSURE SENSORS TO STOP (in mV)
        self.tentacle_ctrl = TentacleController(self.get_logger(), pressure_threshold=self.pressure_threshold)
        self.pos_act = np.zeros(self.num_joints)
        self.prev_ee_cmd = None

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

        # Initialize DataLogger and BatteryMonitor
        self.logger = DataLogger(test_case="logs_tc1")
        self.battery_monitor = BatteryMonitor(dt=0.025)  # to log battery data every 0.025s
        self.start_time = time.time()  # absolute time since node launch
        self.encoder_time = None  # encoder initialization time

        # Initialize REACSA/MANTIS interface
        self.rm = ReacsaMantisInterface(self, self.logger)
        self.reacsa_initialized = False

        # Subscriber for Encoders
        self.sub_abs = self.create_subscription(
            JointState, '/encoder_data', self.encoder_callback, 10)

        # Subscriber for Sensors (pressures + load cells)
        self.sub_sensors = self.create_subscription(
            JointState, '/adc_data', self.sensors_callback, 10)
        
        # Publisher for Motors
        self.pub_stepper = self.create_publisher(JointState, '/stepper_command', 10)

        # Timer Loop
        self.timer = self.create_timer(0.025, self.control_loop)
        self.timer_battery = self.create_timer(0.025, self.log_battery)

    def encoder_callback(self, msg):
        raw_pos = np.array(msg.position[:self.num_joints])
        self.pos_act = raw_pos - self.encoder_offset

        if self.encoder_initialized:
            t = time.time() - self.encoder_time
            self.logger.log_encoder(t, self.pos_act)

        if not self.encoder_initialized:
            self.get_logger().info(f"💽 Encoder initialized: {np.round(np.rad2deg(self.pos_act), 3)}")
            self.encoder_initialized = True
            self.encoder_time = time.time()

    def sensors_callback(self, msg):
        if not self.encoder_initialized:
            return

        t = time.time() - self.encoder_time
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
        if not self.encoder_initialized:
            return

        t = time.time() - self.encoder_time
        power, total_consumption = self.battery_monitor.get_battery_data()

        if power is not None and total_consumption is not None:
            self.logger.log_battery(t, power, total_consumption)

    
    def control_loop(self):
        if not self.encoder_initialized:
            self.get_logger().info("⏳ Waiting for encoder data to initialize...")
            return

        # Relative Time since encoder initialization
        t = time.time() - self.encoder_time
        
        # Publish Command
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.stepper_names
        js.position = [0.0, 0.0, 0.0, 0.0]
        js.effort = [0.0, 0.0, 0.0, 0.0]
        
        ee_cmd = self.tentacle_ctrl.compute_command(t)
        
        if self.prev_ee_cmd == -1.0 and ee_cmd == 0.0:
            js_stop = JointState()
            js_stop.header.stamp = self.get_clock().now().to_msg()
            js_stop.name = self.stepper_names
            js_stop.position = [0.0, 0.0, 0.0, 0.0]
            js_stop.velocity = [0.0, 0.0, 0.0, float(ee_cmd)]
            js_stop.effort = [0.0, 0.0, 0.0, 0.0]

            # Repeated stop command to ensure tentacles halt
            for _ in range(5):
                self.pub_stepper.publish(js_stop)
                time.sleep(0.05)

        # --- Publish current command ---
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.stepper_names
        js.position = [0.0, 0.0, 0.0, 0.0]
        js.velocity = [0.0, 0.0, 0.0, float(ee_cmd)]
        js.effort = [0.0, 0.0, 0.0, 0.0]
        self.pub_stepper.publish(js)

        # --- Update previous state ---
        self.prev_ee_cmd = ee_cmd
        
        if not self.tentacle_ctrl.tentacles_closed:
            self.logger.log_command(t, js.velocity)
        else:
            js.header.stamp = self.get_clock().now().to_msg()
            js.velocity = [0.0, 0.0, 0.0, 69.0]
            self.pub_stepper.publish(js)
            
            self.get_logger().info("🐙 Tentacles closed. Keep logging for 15s...")
            self.timer.cancel()

            # REMAIN ACTIVE for another 15 seconds to log sensors
            end_time = time.time() + 15.0
            while time.time() < end_time:
                # Relaunch the node to allow callbacks for another 15s
                rclpy.spin_once(self, timeout_sec=0.1)

            self.get_logger().info("🧾 Logging terminated after 15s post-tentacle closure.")

    
def main(args=None):
    rclpy.init(args=args)
    node = TC1Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()