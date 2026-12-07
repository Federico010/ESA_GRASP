import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import JointState  # type: ignore
from geometry_msgs.msg import PointStamped  # type: ignore
import numpy as np  # type: ignore
from collections import deque  # type: ignore
import time  # type: ignore
import os, yaml  # File handling
from grasp_hw.utils.trajectory_utils import TrapezoidalTrajectory
from grasp_hw.utils.vision_utils import TargetFilter  # Vision utilities
from grasp_hw.utils.kin_utils import fkin, ikin, transl, normalize_joints  # Kinematics utilities


# Define the PDController class, inheriting from Node
class PIDController(Node):
    def __init__(self):
        # Initialize the node with the name 'pid_controller'
        super().__init__('pid_controller')

        # --------- CONTROL MODE --------- #
        self.use_detection = True  # False = manual target, True = use detection

        # Leggi encoder_offset dai parametri
        self.declare_parameter("encoder_offset", [0.0, 0.0, 0.0])
        self.encoder_offset = np.array(
            self.get_parameter("encoder_offset").get_parameter_value().double_array_value
        )
        # Controllo offset nullo
        if np.allclose(self.encoder_offset, [0.0, 0.0, 0.0]):
            self.get_logger().error("❌ Offset non definito. Run calibration before launching the controller")
        else:
            self.get_logger().info(f"📂 Loaded Offset: {np.round(self.encoder_offset, 3)}")

        # ------- KINEMATIC CONSTANTS ------- #
        self.L1, self.L2, self.l3 = 0.4, 0.4, 0.15
        self.delta_camera = 0.082  # camera offset
        self.delta_ee = 0.13
        self.L3 = self.l3 + self.delta_camera + self.delta_ee

        # ------- TARGET FILTER (batching and distance stability) ------- #
        n_batch = 10  # number of samples per batch
        std_thresh = 0.02  # meters, tolerance of 2 cm on distance
        self.target_filter = TargetFilter(n=n_batch, std_thresh=std_thresh)

        # ------- CONTROL PARAMETERS ------- #
        # Define proportional (Kp), derivative (Kd), and integral (Ki) gains for the controller
        self.Kp = np.array([4.0, 4.0, 2.5])
        self.Kd = 2 * np.sqrt(self.Kp)  # Critical damping based on Kp
        self.Ki = 0.05 * self.Kp  # Small integral gain to reduce steady-state error

        # Define a minimum error threshold for position control (anti-windup)
        self.min_error_threshold = 0.001

        # Define useful positions
        self.num_joints = 3
        self.joint_min = np.deg2rad([-45, -90, -90]) ##### IN CONDIZIONI DEFINITIVE DIVENTANO -90, -120, -120 #####
        self.joint_max = np.deg2rad([ 45,  90,  90]) ##### IN CONDIZIONI DEFINITIVE DIVENTANO 90, 120, 120    #####
        self.pos_target = None  # Desired final joint positions (rad)

        # Integral term
        self.integral_error = np.zeros(self.num_joints)  # Integral of position error
        self.integral_limit = 0.2  # Anti-windup limit (per limitare l'accumulo dell'errore integrale)

        # Define trajectory duration and initialization
        self.traj = None  # Trajectory object
        self.traj_duration = 30  # Duration of trajectory in seconds
        self.start_time = None  # Start time after encoder initialization
        self.init_pos = None  # Starting position
        self.control_start = None  # Start time for trajectory execution
        self.target_received = False  # Flag to indicate if target has been received
        self.stop_done = False  # Flag to indicate if stop command has been fully sent

        # Flags and trajectory objects
        self.encoder_initialized = False  # Wait until absolute encoder is received
        self.controller_active = True  # Control loop flag
        self.last_cmd = np.zeros(self.num_joints)  # Last command for slew rate limiting
        self.max_cmd_rate = 0.1  # Max rate of change of command per cycle

        # ------- TOPICS ------- #
        # Subscribe to encoder topics
        self.sub_abs = self.create_subscription(
            JointState, '/encoder_data', self.absolute_encoder_callback, 10)

        self.sub_target = self.create_subscription(
            PointStamped, '/detected_object_position', self.target_callback, 10)

        self.pub_angles = self.create_publisher(PointStamped, '/angles_monitor', 10)

        # Publisher for joint velocity commands
        self.pub_stepper = self.create_publisher(JointState, '/stepper_command', 10)
        self.stepper_names = ['stepper_1', 'stepper_2', 'stepper_3', 'stepper_ee']

        # Periodic timer for the control loop
        self.timer = self.create_timer(0.025, self.control_loop)


    # Callback for absolute encoder readings (initialization)
    def absolute_encoder_callback(self, msg):
        raw_pos = np.array(msg.position[:self.num_joints])

        if not self.encoder_initialized:
            self.get_logger().info(f"💽 Received first encoder reading: {np.round(raw_pos, 3)} and offset {np.round(self.encoder_offset, 3)}")
            self.init_pos = normalize_joints(raw_pos - self.encoder_offset)  # posizione iniziale
            self.get_logger().info(f"💽 Initial position set to: {np.round(self.init_pos, 3)}")
            self.encoder_initialized = True
            self.start_time = time.time()
            self.get_logger().info(f"🧭 Encoder inizializzato. Offset calcolato = {np.round(self.encoder_offset, 3)}")

            # Se in modalità manuale, genera subito la traiettoria
            if not self.use_detection:
                self.pos_target = np.array([np.deg2rad(40), np.deg2rad(-40), np.deg2rad(0)])
                self.traj = TrapezoidalTrajectory(
                    q0_vec=self.init_pos,
                    qf_vec=self.pos_target,
                    a_max_vec=[0.02, 0.02, 0.02],
                    T=self.traj_duration,
                    dt=0.025
                )
                self.control_start = time.time()
                self.target_received = True
                self.get_logger().info(f"🎯 Target manuale impostato: {np.round(self.pos_target, 3)}")

        # Applica offset e normalizza angoli
        corrected_pos = raw_pos - self.encoder_offset  # posizione corretta con offset
        self.pos_act = normalize_joints(corrected_pos)  # angoli normalizzati in [-pi, pi]
        self.vel_act = np.array(msg.velocity[:self.num_joints])

        # Pubblica angoli attuali per monitoraggio
        msg_out = PointStamped()
        msg_out.header = msg.header
        msg_out.point.x = self.pos_act[0]
        msg_out.point.y = self.pos_act[1]
        msg_out.point.z = self.pos_act[2]
        self.pub_angles.publish(msg_out)


    def target_callback(self, msg: PointStamped):     
        if self.target_received:
            return

        # --- STABILITY FILTER ---
        # Aggiungi campione al filtro
        result = self.target_filter.add_sample(msg.point.x, msg.point.z)

        # Aspetta batch stabile
        if result is None:
            self.get_logger().info(f"📥 Collecting Target samples: {len(self.target_filter._batch)}/{self.target_filter.n}")
            return
        
        # Ricevuto batch completo
        mean_x, mean_z, std_r, accepted = result

        # Controlla stabilità
        if not accepted:
            self.get_logger().warn(f"🚫 Unstable Batch: std(r)={std_r:.4f} ≥ soglia={self.target_filter.std_thresh:.4f}. "f"Scartato batch.")
            return

        # Ora che il target è stabile, verifichiamo se l'encoder è pronto
        if self.init_pos is None:
            self.get_logger().warn("💽 Encoder non ancora ricevuto. Ignoro target.")
            return
        
        # Target Stabilizzato + Encoder pronto
        self.target_received = True  # blocca future ricezioni
        self.get_logger().info(f"📡 Target stabilizzato: X̄={mean_x:.3f}, Z̄={mean_z:.3f}, std(r)={std_r:.4f}")
        # --- #

        # Extract target coordinates
        X = mean_x
        Z = mean_z
        
        # --- INVERSE KINEMATICS + TRAJECTORY GENERATION --- #
        q10 = self.init_pos[0]
        q20 = self.init_pos[1]
        q30 = self.init_pos[2]

        #T_S2B = np.eye(4)
        T_T2W = transl(self.L3, 0, 0)  # transformation from tool to wrist frame

        # Compute current end-effector position
        x_cam, y_cam, _, phi_cam, _, _ = fkin(q10, q20, q30, self.L1, self.L2, self.l3 + self.delta_camera)
        
        # Transformation from camera to base frame
        T_Cam2B = np.array([[np.cos(phi_cam), -np.sin(phi_cam), 0, x_cam],
              [np.sin(phi_cam), np.cos(phi_cam), 0, y_cam],
              [0, 0, 1, 0],
              [0, 0, 0, 1]])
        
        T_G2Cam = transl(Z, X, 0)  # transformation from goal to camera frame
        T_G2B_pre = T_Cam2B @ T_G2Cam  # transformation from goal to base frame (align to camera axes)
        x_target, y_target = T_G2B_pre[0, 3], T_G2B_pre[1, 3]  # target position in base frame (align to camera axes)

        # Compute angle theta for orientation
        theta = np.arctan2(y_target, x_target)
        # Recompute T_G2B with end-effector orientation aligned to target
        T_G2B = np.array([[np.cos(theta), -np.sin(theta), 0, x_target],
                          [np.sin(theta), np.cos(theta), 0, y_target],
                          [0, 0, 1, 0],
                          [0, 0, 0, 1]])

        self.get_logger().info(f"init_pos: {np.round(self.init_pos, 3)}")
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

        if r < r_min or r > r_max:
            self.get_logger().error(
                f"🚫 Target fuori dal workspace: r={r:.3f} m (consentito [{r_min:.3f}, {r_max:.3f}])"
            )
            return
        # --- #
        
        q1, q2, q3 = ikin(T_G2B, np.eye(4), T_T2W, self.L1, self.L2, logger=self.get_logger())

        self.pos_target = np.array([q1[1], q2[1], q3[1]], dtype=float)  # type: ignore # prima soluzione (es. elbow-down)
        
        # Genera traiettoria trapezoidale
        self.traj = TrapezoidalTrajectory(
            q0_vec=self.init_pos,
            qf_vec=self.pos_target,
            a_max_vec=[0.02, 0.02, 0.02],
            T=self.traj_duration,
            dt=0.025
        )

        self.control_start = time.time()
        self.target_received = True  # blocca ricezione futuri target
        self.get_logger().info(f"🛤️ Nuova traiettoria generata verso {np.round(self.pos_target, 3)}")


    # Main control loop for PID + damping velocity controller
    def control_loop(self):
        if self.start_time is None:
            self.get_logger().info(f'⏳ Waiting for encoder data to initialize...')
            return
        
        # Aspetta il target in caso non sia ancora arrivato, modalità detection
        if self.use_detection and not self.target_received:
            self.get_logger().info(f'⏱️ In attesa del target...')
            return

        now = time.time()
        raw_t = now - self.start_time

        # Aspetta 5s prima di iniziare
        if raw_t < 5.0:
            self.get_logger().info(f'WAIT: {raw_t:.2f}s')
            return

        else:
            if self.control_start is None:
                self.control_start = now

            t = now - self.control_start

            if self.traj is None:
                self.get_logger().warn("⚠️ Nessuna traiettoria inizializzata. Attendo...")
                return

            # TODO: aggiungere folding iniziale
        
            # Valuta la traiettoria trapezoidale nell'istante attuale
            traj_pos, traj_vel, _ = self.traj.evaluate(t)
            self.get_logger().info(f"[{t:.2f}s] Desired pos: {np.round(traj_pos, 3)}, Desired vel: {np.round(traj_vel, 3)}")

            # Errori posizione e velocità
            err_pos = traj_pos - self.pos_act
            err_vel = traj_vel - self.vel_act

            # Anti-windup integrale
            err_pos[np.abs(err_pos) < self.min_error_threshold] = 0.0
            self.integral_error += err_pos * 0.025
            self.integral_error = np.clip(self.integral_error, -self.integral_limit, self.integral_limit)

            # Comando = PID + feedforward
            cmd = traj_vel + self.Kp * err_pos + self.Kd * err_vel + self.Ki * self.integral_error
            cmd = np.clip(cmd, -1.2, 1.2)

            # Slew rate limiter
            delta_cmd = cmd - self.last_cmd
            delta_cmd = np.clip(delta_cmd, -self.max_cmd_rate, self.max_cmd_rate)
            cmd = self.last_cmd + delta_cmd
            self.last_cmd = cmd.copy()
            
            # Pubblica comando
            ee_cmd = 0.0  # comando per il tentacolo (-1=apre, 0=fermo, 1=chiude)
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = self.stepper_names
            js.position = [0.0, 0.0, 0.0, 0.0]
            js.velocity = [float(cmd[0]), float(cmd[1]), float(cmd[2]), float(ee_cmd)]
            js.effort = [0.0, 0.0, 0.0, 0.0]
            self.pub_stepper.publish(js)

            # Logging for debugging
            self.get_logger().info(f'\n📍 [t = {t:.2f}s] CONTROL STATUS')
            self.get_logger().info(f'  ⏱️ RAW T: {raw_t:.2f}s')
            self.get_logger().info(f'  ▶ Current position: {np.round(self.pos_act, 3)}')
            self.get_logger().info(f'  🔁 Current velocity:  {np.round(self.vel_act, 4)}')
            self.get_logger().info(f'  🎯 Desired position:     {np.round(traj_pos, 3)}')
            self.get_logger().info(f'  ➕ Position error:  {np.round(err_pos, 4)}')
            self.get_logger().info(f'  ➖ Velocity error:  {np.round(err_vel, 4)}')
            self.get_logger().info(f'  🛠️ Command:   {np.round(cmd, 3)}')

            # Condizione di arresto
            joint_err = np.abs(err_pos) < 0.005
            joint_vel_err = np.abs(err_vel) < 0.005
            if t > self.traj_duration and np.all(joint_err) and np.all(joint_vel_err):
                self.get_logger().info(f'✅ Arrivato al target. Arresto del controller.')
                
                # Pubblica comando di arresto e chiusura tentacolo per motori
                js_stop = JointState()
                js_stop.header.stamp = self.get_clock().now().to_msg()
                js_stop.name = self.stepper_names
                js_stop.position = [0.0, 0.0, 0.0, 0.0]
                js_stop.velocity = [0.0, 0.0, 0.0, 1.0]
                js_stop.effort = [0.0, 0.0, 0.0, 0.0]

                # Salva messaggio e avvia timer per ripubblicarlo 3 volte
                self.stop_msg = js_stop
                self.stop_repeats = 3
                self.stop_timer = self.create_timer(0.01, self.publish_stop_msg)

    def publish_stop_msg(self):
        if self.stop_repeats > 0:
            self.pub_stepper.publish(self.stop_msg)
            self.stop_repeats -= 1
        else:
            if not self.stop_done:
                self.get_logger().info("✅ Stop command sent 3 times. Controller fully stopped.")
                self.stop_done = True

            self.stop_timer.cancel()
            self.controller_active = False
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)  # Initialize ROS 2
    node = PIDController()  # Create node instance
    rclpy.spin(node)  # Keep node running
    node.destroy_node()  # Clean up
    rclpy.shutdown()  # Shutdown ROS 2

if __name__ == '__main__':
    main()