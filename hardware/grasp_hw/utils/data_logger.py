import csv, json, yaml
from pathlib import Path
import cv2
import time
import datetime
import rclpy  # type: ignore


class DataLogger:
    def __init__(self, base_dir="data_logs", test_case="logs"):
        self.closed = False
        self.last_log_times = {}
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")

        # Create directory structure
        self.run_dir = Path(base_dir) / Path(test_case) / f"run_{timestamp}"
        self.run_dir.mkdir(parents=True, exist_ok=True)

        # Encoder
        self.encoder_file = open(self.run_dir / "encoder.csv", "w", newline="")
        self.encoder_writer = csv.writer(self.encoder_file)
        self.encoder_writer.writerow(["time_s", "joint1", "joint2", "joint3"])

        # Motor commands
        self.command_file = open(self.run_dir / "command.csv", "w", newline="")
        self.command_writer = csv.writer(self.command_file)
        self.command_writer.writerow(["time_s", "cmd_joint1", "cmd_joint2", "cmd_joint3", "cmd_ee"])

        # Pressures (10 channels)
        self.pressure_file = open(self.run_dir / "pressure.csv", "w", newline="")
        self.pressure_writer = csv.writer(self.pressure_file)
        self.pressure_writer.writerow(["time_s"] + [f"p{i+1}" for i in range(10)])

        # Load cells (2 channels)
        self.load_file = open(self.run_dir / "loadcells.csv", "w", newline="")
        self.load_writer = csv.writer(self.load_file)
        self.load_writer.writerow(["time_s", "load1", "load2"])

        # Battery Log
        self.battery_file = open(self.run_dir / "battery.csv", "w", newline="")
        self.battery_writer = csv.writer(self.battery_file)
        self.battery_writer.writerow(["time_s", "power_W", "total_consumption_Wh"])

        # 3D Target Position
        self.vision_file = open(self.run_dir / "vision.csv", "w", newline="")
        self.vision_writer = csv.writer(self.vision_file)
        self.vision_writer.writerow(["time_s", "x", "y", "z"])

        # REACSA Pose
        self.reacsa_file = open(self.run_dir / "reacsa.csv", "w", newline="")
        self.reacsa_writer = csv.writer(self.reacsa_file)
        self.reacsa_writer.writerow(["time_s", "x", "y", "z", "qx", "qy", "qz", "qw"])

        # MANTIS Pose
        self.mantis_file = open(self.run_dir / "mantis.csv", "w", newline="")
        self.mantis_writer = csv.writer(self.mantis_file)
        self.mantis_writer.writerow(["time_s", "x", "y", "z", "qx", "qy", "qz", "qw"])

    # --- Internal Utility for formatting time ---
    def _fmt_time(self, t: float) -> str:
        return f"{t:.2f}"
    
    # --- Throttling mechanism ---
    def should_log(self, key, period):
        now = time.time()
        last = self.last_log_times.get(key, 0.0)
        if now - last >= period:
            self.last_log_times[key] = now
            return True
        return False

    def log_encoder(self, t, joints):
        if self.closed:
            return
        self.encoder_writer.writerow([self._fmt_time(t)] + list(joints))

    def log_command(self, t, commands):
        if self.closed:
            return
        self.command_writer.writerow([self._fmt_time(t)] + list(commands))

    def log_pressure(self, t, pressures):
        if self.closed:
            return
        self.pressure_writer.writerow([self._fmt_time(t)] + list(pressures))

    def log_loadcells(self, t, loads):
        if self.closed:
            return
        self.load_writer.writerow([self._fmt_time(t)] + list(loads))
        
    def log_battery(self, t, power, total_consumption):
        if self.closed:
            return
        self.battery_writer.writerow([self._fmt_time(t), f"{power:.3f}", f"{total_consumption:.3f}"])

    def log_vision(self, t, x, y, z):
        if self.closed:
            return
        self.vision_writer.writerow([self._fmt_time(t), x, y, z])

    def log_reacsa(self, t, pose):
        if self.closed:
            return
        self.reacsa_writer.writerow([self._fmt_time(t)] + list(pose))

    def log_mantis(self, t, pose):
        if self.closed:
            return
        self.mantis_writer.writerow([self._fmt_time(t)] + list(pose))

    def save_image(self, img, name):
        cv2.imwrite(str(self.run_dir / f"{name}.png"), img)

    def save_json(self, data, name="metadata.json"):
        with open(self.run_dir / name, "w") as f:
            json.dump(data, f, indent=2)

    def save_yaml(self, data, name="config.yaml"):
        with open(self.run_dir / name, "w") as f:
            yaml.safe_dump(data, f)

    def close(self):
        if not self.closed:
            self.encoder_file.close()
            self.command_file.close()
            self.pressure_file.close()
            self.load_file.close()
            self.battery_file.close()
            self.vision_file.close()
            self.reacsa_file.close()
            self.mantis_file.close()
            self.closed = True

def post_logging(node, duration_s=15.0):
    end_time = time.time() + duration_s
    node.get_logger().info(f"🕒 Post-logging active for {duration_s} s...")

    # During these 15 s the timer keeps calling control_loop()
    while time.time() < end_time:
        time.sleep(0.025)

    # Now you can close the logger and stop the timer
    node.get_logger().info("🧾 Logging terminated after post-logging period.")
    node.timer.cancel()
    if hasattr(node, "logger") and not node.logger.closed:
        node.logger.close()