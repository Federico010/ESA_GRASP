#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import PoseStamped
from grasp_hw.controller.platform_control import ReacsaMantisInterface
from grasp_hw.utils.data_logger import DataLogger
import time


class FakePublisherNode(Node):
    def __init__(self):
        super().__init__('fake_publisher_node')

        # Variabili di stato
        self.reacsa_initialized = False
        self.mantis_initialized = False
        self.reacsa_rotating = False       # true durante rotazione
        self.rotation_in_progress = False  # true se timer attivo
        self.rotation_count = 0            # quante rotazioni fatte
        self.max_rotations = 8             # 8x45° = 360°
        self.last_reacsa_yaw = None
        self.last_reacsa_time = None
        self.angular_velocity = 0.0
        self.rotation_complete_pending = False
        self.angular_threshold = 0.01      # Imposta il valore per la soglia di velocità angolare
        self.min_rotation_duration = 1.0   # Imposta il tempo minimo per evitare falsi positivi
        self.last_detection_check = None
        self.detection_wait_time = 12.0    # Tempo di attesa tra le rilevazioni
        self.done = False

        # REACSA Joy publisher
        self.reacsa_joy_pub = self.create_publisher(Joy, '/reacsa/joy', 10)
        self.reacsa_joy_timer = self.create_timer(1.0, self.publish_fake_reacsa_joy)
        #self.mantis_joy_timer = self.create_timer(1.0, self.publish_fake_mantis_joy)
        
        self.reacsa_pose = self.create_subscription(
            PoseStamped, '/reacsa/pose', self.reacsa_callback, 10)
        self.mantis_pose = self.create_subscription(
            PoseStamped, '/mantis/pose', self.mantis_callback, 10)
        
        self.rm = ReacsaMantisInterface(self, None)
        self.logger = DataLogger(test_case="logs_fake_publisher")

        self.start_time = time.time()
        self.first_time = True
        self.last_reacsa_pose = None
        self.last_mantis_pose = None

        self.get_logger().info("🧩 FakePublisherNode avviato (target + encoder + REACSA joy).")

    def reacsa_callback(self, msg: PoseStamped):
        """Callback per pose REACSA: logging + stima velocità angolare."""
        # Salva ultima posa
        self.last_reacsa_pose = msg
        
        # self.get_logger().info(f"📍 Posa REACSA ricevuta: \n p_x: {msg.pose.position.x}, p_y: {msg.pose.position.y}, p_z: {msg.pose.position.z}" + 
        #                        f"\n q_x: {msg.pose.orientation.x}, q_y: {msg.pose.orientation.y}, q_z: {msg.pose.orientation.z}, q_w: {msg.pose.orientation.w}")

        # Calcola velocità angolare usando l'interfaccia RM
        yaw, now, self.angular_velocity, rotation_complete = self.rm.compute_reacsa_angular_velocity(
            msg,
            getattr(self, "last_reacsa_yaw", None),
            getattr(self, "last_reacsa_time", None),
            threshold=self.angular_threshold,  # ora questo parametro esiste
            min_dt=self.min_rotation_duration
        )

        # Aggiorna sempre yaw/time per la prossima iterazione
        self.last_reacsa_yaw = yaw
        self.last_reacsa_time = now

        # --- Controlla se la rotazione è completata ---
        if rotation_complete and self.reacsa_rotating and not self.rotation_complete_pending:
            self.rotation_complete_pending = True
            self.get_logger().info(f"🌀 Rotazione REACSA terminata: ω={self.angular_velocity:.3f} rad/s")
            self.rotation_complete_callback()
        
        if self.logger.should_log("reacsa", 0.025):
            p = msg.pose.position
            q = msg.pose.orientation
            t = time.time() - self.start_time
            self.logger.log_reacsa(t, [p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            
    # # --- ROTAZIONE REACSA --- #
    # def reacsa_rotate(self):
    #     """Ruota REACSA di 45° a step finché non viene trovato il target."""
    #     # Evita di ruotare se già in rotazione
    #     if self.reacsa_rotating or self.rotation_in_progress:
    #         return

    #     # Se abbiamo fatto un giro completo, fermati
    #     if self.rotation_count >= self.max_rotations:
    #         self.get_logger().warn("⚠️ Nessun target rilevato dopo rotazione completa (360°). Fermando ricerca.")
    #         self.rm.maintain_position(True)
    #         self.get_logger().info(
    #             "\n🧭 Ricerca terminata.\n"
    #             "   ➤ Nessun target rilevato dopo 360°.\n"
    #             "   ➤ REACSA ora in mantenimento posizione.\n"
    #             "   ➤ Test Case 3 chiuso con successo."
    #         )
    #         self.timer.cancel()
    #         self.logger.close()
    #         return

    #     # Avvia rotazione
    #     self.reacsa_rotating = True
    #     self.rotation_in_progress = True
    #     self.rotation_count += 1
    #     self.rotation_complete_pending = False  # resetta flag

    #     self.get_logger().info(f"🔄 Avvio rotazione {self.rotation_count}/8 (45°)...")

    def rotation_complete_callback(self):
        """Chiamata quando una rotazione è completata."""
        self.reacsa_rotating = False
        self.rotation_in_progress = False
        self.get_logger().info("✅ Rotazione completata, controllo detection...")

        # Reset del timer di attesa target dopo la rotazione
        self.last_detection_check = time.time()
        
        # Turns detection back on after waiting for 2 seconds
        self.create_timer(2.0, lambda: self.get_logger().info("👁️ Detection riattivata"))
        
    def mantis_callback(self, msg: PoseStamped):
        self.last_mantis_pose = msg
        if self.logger.should_log("mantis", 0.025):
            p = msg.pose.position
            q = msg.pose.orientation
            t = time.time() - self.start_time
            self.logger.log_mantis(t, [p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    #     self.get_logger().info(f"📍 Posa MANTIS ricevuta: {p.x}, {p.y}, {p.z}")
    #     self.get_logger().info(f"🌀 Orientamento MANTIS ricevuto: {q.x}, {q.y}, {q.z}, {q.w}")

    def mantis_initialize(self):
        if not self.mantis_initialized and self.encoder_initialized:
            # Set MANTIS floating mode
            self.rm.set_mantis_floating(True)
            self.get_logger().info("🤖 MANTIS floating mode activated.")
            self.mantis_initialized = True
        
    def publish_fake_reacsa_joy(self):
        if self.last_reacsa_pose is not None and not self.done:
            self.get_logger().info("📍 Posa ricevuta, eseguendo rotazione...")
            self.rm.send_waypoint(dx=0.0, dy=-1.0, dth=0.0)
            self.done = True
            time.sleep(0.5)
            # self.rm.set_reacsa_floating(False)
        else:
            if self.last_reacsa_pose is None:
                self.get_logger().warn("⚠️ No REACSA pose available, rotazione non eseguita.")
            if self.done:
                return
            
    def publish_fake_mantis_joy(self):
        if not self.done:
            self.get_logger().info("📍 Posa ricevuta, eseguendo movimento...")
            # time.sleep(10.0)
            # self.rm.set_mantis_floating(True)
            self.get_logger().info("MANTIS Floating.")
            self.done = True
        else:
            if self.last_mantis_pose is None:
                self.get_logger().warn("⚠️ No MANTIS pose available, movimento non eseguito.")
            if self.done:
                return

        
def main(args=None):
    rclpy.init(args=args)
    node = FakePublisherNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()