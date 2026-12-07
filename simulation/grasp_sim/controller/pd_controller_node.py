#!/usr/bin/env python3
import rclpy  
from rclpy.node import Node  
from sensor_msgs.msg import JointState  
from std_msgs.msg import Float64MultiArray  
import numpy as np 
import time 
from controller.trajectory_utils import TrapezoidalTrajectory


class PDController(Node):
    def __init__(self):
        super().__init__('pd_controller')

        # Define proportional (Kp), derivative (Kd), and integral (Ki) gains for the controller
        self.Kp = np.array([4.0, 4.0, 2.5])
        self.Kd = 2 * np.sqrt(self.Kp)  # Critical damping based on Kp
        self.Ki = 0.05 * self.Kp  # Small integral gain to reduce steady-state error

        # Define a minimum error threshold for position control
        self.min_error_threshold = 0.001

        # Define the number of joints and desired positions/velocities
        self.num_joints = 3
        self.pos_des = np.array([np.pi/30, 0, 0])  # Desired final joint positions (rad)
        self.vel_des = np.zeros(self.num_joints)  # Desired joint velocities

        # Initialize variables for position and velocity tracking
        self.vel_act = np.zeros(self.num_joints)  # Filtered actual joint velocities
        self.pos_act = np.zeros(self.num_joints)  # Filtered actual joint positions

        self.integral_error = np.zeros(self.num_joints)  # Integral of position error
        self.integral_limit = 0.2  # Anti-windup limit (per limitare l'accumulo dell'errore integrale)

        # Define trajectory duration and initialization
        self.traj_duration = 30  # Duration of trajectory in seconds
        self.start_time = None  # Start time after encoder initialization
        self.init_pos = None  # Starting position for spline generation
        self.control_start = None  # Start time for trajectory execution

        # Flags and trajectory objects
        self.encoder_initialized = False  # Wait until absolute encoder is received
        self.spline = None  # Cubic spline for position trajectory
        self.controller_active = True  # Control loop flag
        self.last_cmd = np.zeros(self.num_joints)  # Last command for slew rate limiting
        self.max_cmd_rate = 0.1  # Max rate of change of command per cycle

        self.sub_abs = self.create_subscription(
            JointState, '/absolute_encoder_readings', self.absolute_encoder_callback, 10)

        self.pub_cmd = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)

        self.timer = self.create_timer(0.025, self.control_loop)

    def absolute_encoder_callback(self, msg):
        if not self.encoder_initialized:
            self.init_pos = np.array(msg.position[:self.num_joints])
            self.control_start = None

            # Ora che self.init_pos è inizializzato, si può creare la traiettoria
            self.traj = TrapezoidalTrajectory(
                q0_vec=self.init_pos,
                qf_vec=self.pos_des,
                a_max_vec=[0.02, 0.02, 0.02],
                T=self.traj_duration,
                dt=0.025
            )

            self.encoder_initialized = True  # Dopo tutto il setup
            self.start_time = time.time()
            
        # Aggiorna i valori attuali ogni volta
        self.vel_act = np.array(msg.velocity[:self.num_joints])
        self.pos_act = np.array(msg.position[:self.num_joints])

    def control_loop(self):
        if not self.encoder_initialized or not self.controller_active:
            self.init_pos = np.array([-np.pi/2, 2*np.pi/3, -np.pi/6])
            return

        now = time.time()
        raw_t = now - self.start_time

        # Aspetta 5.5s prima di iniziare
        if raw_t < 5.5:
            self.get_logger().info(f'WAIT: {raw_t:.2f}s')
            return

        else:
            if self.control_start is None:
                self.control_start = now

            t = now - self.control_start
        
            # Valuta la traiettoria trapezoidale
            traj_pos, traj_vel, _ = self.traj.evaluate(t)
            self.get_logger().info(f"[{t:.2f}s] Desired pos: {np.round(traj_pos, 3)}, Desired vel: {np.round(traj_vel, 3)}")

            # Errori posizione e velocità
            err_pos = traj_pos - self.pos_act
            err_vel = traj_vel - self.vel_act

            # Anti-windup integrale
            err_pos[np.abs(err_pos) < self.min_error_threshold] = 0.0
            self.integral_error += err_pos * 0.025
            self.integral_error = np.clip(self.integral_error, -self.integral_limit, self.integral_limit)

            # Comando = PD + I + feedforward
            cmd = traj_vel + self.Kp * err_pos + self.Kd * err_vel + self.Ki * self.integral_error
            cmd = np.clip(cmd, -1.2, 1.2)

            # Slew rate limiter
            delta_cmd = cmd - self.last_cmd
            delta_cmd = np.clip(delta_cmd, -self.max_cmd_rate, self.max_cmd_rate)
            cmd = self.last_cmd + delta_cmd
            self.last_cmd = cmd.copy()

            # Pubblica comando
            out_msg = Float64MultiArray()
            out_msg.data = list(cmd)
            self.pub_cmd.publish(out_msg)

            # Logging for debugging
            self.get_logger().info(f'\n📍 [t = {t:.2f}s] CONTROL STATUS')
            self.get_logger().info(f'  ⏱️ RAW T: {raw_t:.2f}s')
            self.get_logger().info(f'  ▶ Current position: {np.round(self.pos_act, 3)}')
            self.get_logger().info(f'  🎯 Target spline:     {np.round(traj_pos, 3)}')
            self.get_logger().info(f'  ➕ Position error:  {np.round(err_pos, 4)}')
            self.get_logger().info(f'  ➖ Velocity error:  {np.round(err_vel, 4)}')
            self.get_logger().info(f'  🔁 Current velocity:  {np.round(self.vel_act, 4)}')
            self.get_logger().info(f'  🛠️ Command:   {np.round(cmd, 3)}')

            # Condizione di arresto
            joint_err = np.abs(err_pos) < 0.04
            joint_vel_err = np.abs(err_vel) < 0.04
            if t > self.traj_duration and np.all(joint_err) and np.all(joint_vel_err):
                self.get_logger().info(f'✅ Arrivato al target. Arresto del controller.')
                self.controller_active = False
                self.timer.cancel()
                stop_msg = Float64MultiArray()
                stop_msg.data = [0.0] * self.num_joints
                self.pub_cmd.publish(stop_msg)

def main(args=None):
    rclpy.init(args=args) 
    node = PDController()
    rclpy.spin(node)  
    node.destroy_node()
    rclpy.shutdown() 

if __name__ == '__main__':
    main()