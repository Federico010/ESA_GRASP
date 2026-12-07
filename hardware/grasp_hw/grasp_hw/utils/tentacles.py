import numpy as np
import time


class TentacleController:
    def __init__(self, logger, pressure_threshold=900, max_duration=8.0):
        """
        logger: ROS2 Node.get_logger() object
        pressure_threshold: minimum pressure threshold to consider the tentacles closed
        """
        self.logger = logger
        self.pressure_threshold = pressure_threshold
        self.max_duration = max_duration
        self.tentacles_closed = False
        self.current_pressures = None
        self.start_time = None

    def update_pressures(self, pressures):
        """Updates the current pressure values (array/list of 10 sensors)."""
        self.current_pressures = np.array(pressures)

    def compute_command(self, t):
        """
        Computes the command for the end-effector (tentacles) based on time and pressures.
        Returns ee_cmd (float).
        """
        ee_cmd = 0.0

        if t < 2.0:
            ee_cmd = 0.0
            self.logger.info(f"[{t:.2f}s] ⏸ Waiting...")
        else:
            if not self.tentacles_closed:
                ee_cmd = -1.0
                self.logger.info(f"[{t:.2f}s] 🔴 Closing tentacles...")

                if self.current_pressures is not None and len(self.current_pressures) >= 10:
                    # Group 1: p1–p5
                    top2_group1 = np.sort(self.current_pressures[:5])[-2:]
                    # Group 2: p6–p10
                    top2_group2 = np.sort(self.current_pressures[5:10])[-2:]

                    # Stop conditions
                    closed_condition = np.all(top2_group1 >= self.pressure_threshold) or np.all(top2_group2 >= self.pressure_threshold)
                    elapsed = t
                    timeout_condition = (elapsed) >= self.max_duration

                    if closed_condition or timeout_condition:
                        time.sleep(1.0)
                        ee_cmd = 0.0
                        reason = "pressure threshold" if closed_condition else "timeout"
                        self.logger.info(
                            f"🐙 Tentacles closed (reason: {reason}). "
                            f"(top2 p1–p5={top2_group1}, top2 p6–p10={top2_group2}, "
                            f"elapsed={elapsed:.1f}s)"
                        )
                        self.tentacles_closed = True

        return ee_cmd