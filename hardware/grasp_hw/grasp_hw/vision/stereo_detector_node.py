import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from rclpy.qos import qos_profile_sensor_data  # type: ignore
from sensor_msgs.msg import Image, CameraInfo  # type: ignore
from geometry_msgs.msg import PointStamped  # type: ignore
from cv_bridge import CvBridge  # type: ignore
from std_msgs.msg import Bool  # type: ignore
import cv2
from pathlib import Path
import shutil
from grasp_hw.vision.detector import get_detector
from grasp_hw.utils.vision_utils import match_bboxes_y_axis, triangulate, TargetFilter


class StereoDetectorNode(Node):
    def __init__(self):
        super().__init__('stereo_detector_node')

        for side in ["left", "right"]:
            img_dir = Path.home() / ".grasp" / "images" / side
            if img_dir.exists():
                shutil.rmtree(img_dir)
            img_dir.mkdir(parents=True, exist_ok=True)

        self.last_position = None
        # --- Filtering Candidates ---
        self.declare_parameter('min_area_px', 250)
        self.declare_parameter('topk', 4)
        self.declare_parameter('max_dy_px', 45)
        self.min_area_px = int(self.get_parameter('min_area_px').value)
        self.topk        = int(self.get_parameter('topk').value)
        self.max_dy_px   = int(self.get_parameter('max_dy_px').value)

        # --- Corrections / Override Calibration ---
        # z_scale applies a scale to the depth (and thus also to X/Y which depend on Z).
        # y_offset_m adds a bias in meters on the Y-axis (height), to align with the physical reference.
        self.declare_parameter('z_scale', 1.0)
        self.declare_parameter('y_offset_m', 0.0)
        self.declare_parameter('x_offset_m', 0.0)
        self.z_scale   = float(self.get_parameter('z_scale').value)
        self.y_off_m   = float(self.get_parameter('y_offset_m').value)
        self.x_off_m   = float(self.get_parameter('x_offset_m').value)

        # Optional overrides for fx and baseline if CameraInfo is inconsistent
        self.declare_parameter('fx_override', 0.0)           # 0 = do not use override
        self.declare_parameter('baseline_mm', 0.0)           # 0 = do not use override
        self.fx_override    = float(self.get_parameter('fx_override').value)
        self.baseline_force = float(self.get_parameter('baseline_mm').value)

        # Detector & bridge
        self.bridge   = CvBridge()
        self.detector = get_detector()

        # Rectified Images
        self.sub_left  = self.create_subscription(
            Image, "/left/image_rect", self.left_cb, qos_profile_sensor_data)
        self.sub_right = self.create_subscription(
            Image, "/right/image_rect", self.right_cb, qos_profile_sensor_data)

        self.left_img = None
        self.right_img = None

        # CameraInfo
        self.fx = None; self.cx = None; self.cy = None
        self.baseline_mm = None
        self.P_left = None; self.P_right = None
        self._calib_logged = False

        self.create_subscription(CameraInfo, "/left/camera_info",
                                 self.left_info_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/right/camera_info",
                                 self.right_info_cb, qos_profile_sensor_data)
        
        self.encoder_ready = False
        self.sub_encoder_ready = self.create_subscription(Bool, '/encoder_ready', self.encoder_ready_cb, 10)
        self.target_stabilized = False
        self.sub_stabilized = self.create_subscription(Bool, '/target_stabilized', self.stabilized_cb, 10)

        # Output 3D
        self.pub_point = self.create_publisher(PointStamped, "/detected_object_position", 10)

        # Filter for unstable targets
        self.target_filter = TargetFilter(n=10, std_thresh=0.02)

        # Save debug (once)
        self.left_save_counter = 0; self.max_left_saves = 2
        self.right_save_counter = 0; self.max_right_saves = 2

        self._logged_missing_calib = False
        self.get_logger().info("StereoDetectorNode ready: using /left/right/image_rect + CameraInfo.")

    # -------- Encoder Ready --------
    def encoder_ready_cb(self, msg):
        if msg.data:
            self.encoder_ready = True

    # -------- CameraInfo --------
    def left_info_cb(self, msg: CameraInfo):
        p = list(msg.p) if hasattr(msg, "p") else None
        if p and len(p) >= 12:
            self.P_left = p
            fx = float(p[0]); cx = float(p[2]); cy = float(p[6])
            if self.fx_override > 0:
                self.fx = float(self.fx_override)
            else:
                self.fx = fx
            self.cx = cx; self.cy = cy
            self._logged_missing_calib = False
            self._maybe_log_calib()
        else:
            self.get_logger().warn("LEFT CameraInfo.P not valid.")

    def right_info_cb(self, msg: CameraInfo):
        p = list(msg.p) if hasattr(msg, "p") else None
        if p and len(p) >= 12:
            self.P_right = p
            fx_r = float(p[0]); tx = float(p[3])  # = fx * (-B)
            if self.baseline_force > 0:
                self.baseline_mm = float(self.baseline_force)
            elif fx_r != 0.0:
                B_m = -tx / fx_r
                self.baseline_mm = abs(B_m * 1000.0)
            self._maybe_log_calib()
        else:
            self.get_logger().warn("RIGHT CameraInfo.P not valid.")

    def _maybe_log_calib(self):
        if (not self._calib_logged
            and self.fx is not None and self.cx is not None and self.cy is not None
            and self.baseline_mm is not None and self.baseline_mm > 0):
            self.get_logger().info(
                f"Calib: fx={self.fx:.3f}, cx={self.cx:.3f}, cy={self.cy:.3f}, "
                f"B={self.baseline_mm:.2f} mm | z_scale={self.z_scale:.3f}, "
                f"x_off={self.x_off_m:.3f} m, y_off={self.y_off_m:.3f} m"
            )
            self._calib_logged = True

    def _have_calib(self) -> bool:
        return (self.fx is not None and self.cx is not None and
                self.cy is not None and self.baseline_mm is not None and self.baseline_mm > 0)
    
    # -------- Target Stabilized --------
    def stabilized_cb(self, msg):
        if msg.data:
            self.target_stabilized = True

    # -------- Images --------
    def left_cb(self, msg: Image):
        self.left_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.save_left_image(); self.process()

    def right_cb(self, msg: Image):
        self.right_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.save_right_image(); self.process()

    # -------- Save Debug --------
    def save_left_image(self):
        if self.left_img is None or self.left_save_counter >= self.max_left_saves:
            return

        detections = self.detector.detect(self.left_img)
        filtered = self._filter_candidates(detections, "L")
        if not filtered or self.last_position is None:
            return

        x, y, w, h = filtered[0]["bbox"]
        label = filtered[0].get("label", "obj")
        score = filtered[0].get("score", 0.0)
        x3d, y3d, z3d = self.last_position

        img = self.left_img.copy()
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(img, f"{label} ({x3d:.3f}, {y3d:.3f}, {z3d:.3f})", (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        timestamp = int(self.get_clock().now().nanoseconds * 1e-6)
        base_dir = Path.home() / ".grasp" / "images" / "left"
        base_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(base_dir / f"left_detected_{timestamp}.png"), img)
        self.get_logger().info("📸 Saved left image")
        self.left_save_counter += 1

    def save_right_image(self):
        if self.right_img is None or self.right_save_counter >= self.max_right_saves:
            return

        detections = self.detector.detect(self.right_img)
        filtered = self._filter_candidates(detections, "R")
        if not filtered or self.last_position is None:
            return

        x, y, w, h = filtered[0]["bbox"]
        label = filtered[0].get("label", "obj")
        score = filtered[0].get("score", 0.0)
        x3d, y3d, z3d = self.last_position

        img = self.right_img.copy()
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(img, f"{label} ({x3d:.3f}, {y3d:.3f}, {z3d:.3f})", (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        timestamp = int(self.get_clock().now().nanoseconds * 1e-6)
        base_dir = Path.home() / ".grasp" / "images" / "right"
        base_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(base_dir / f"right_detected_{timestamp}.png"), img)
        self.get_logger().info("📸 Saved right image")
        self.right_save_counter += 1

    # -------- Internal Utilities --------
    def _filter_candidates(self, dets, side: str):
        kept = []
        for d in dets:
            x,y,w,h = d["bbox"]
            area = w*h
            if area < self.min_area_px:
                continue
            kept.append({**d, "area": area})
        kept.sort(key=lambda d: d.get("score", d["area"]), reverse=True)
        return kept[:self.topk]

    # -------- pipeline --------
    def process(self):
        if not self.encoder_ready:
            return
        
        if self.target_stabilized:
            return

        if self.left_img is None or self.right_img is None:
            return
        if not self._have_calib():
            if not self._logged_missing_calib:
                self.get_logger().warn("Waiting for CameraInfo: fx, cx, cy and baseline…")
                self._logged_missing_calib = True
            return

        det_left  = self.detector.detect(self.left_img,  debug_name=None)
        det_right = self.detector.detect(self.right_img, debug_name=None)

        candL = self._filter_candidates(det_left, "L")
        candR = self._filter_candidates(det_right, "R")
        if not candL or not candR:
            return

        try:
            matches = match_bboxes_y_axis(candL, candR, self.max_dy_px)
        except TypeError:
            matches = match_bboxes_y_axis(candL, candR)

        if not matches and len(candL) == 1 and len(candR) == 1:
            matches = [(candL[0], candR[0])]
        if not matches:
            return

        bboxL, bboxR = matches[0]
        pos3D_mm = triangulate(
            bboxL["bbox"], bboxR["bbox"], self.fx, self.baseline_mm, self.cx, self.cy
            ) 
        if pos3D_mm is None:
            return

        # --- Apply scale and bias ---
        X, Y, Z = [v/1000.0 for v in pos3D_mm]   # mm -> m
        if self.z_scale != 1.0:
            X *= self.z_scale
            Y *= self.z_scale
            Z *= self.z_scale
        X += self.x_off_m
        Y += self.y_off_m

        self.last_position = (X, Y, Z)

        point = PointStamped()
        point.header.frame_id = "stereo_center_optical_frame"
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x = X; point.point.y = Y; point.point.z = Z

        self.pub_point.publish(point)
        if not self.target_stabilized:
            self.get_logger().info(
                f"🎯 Position (center): x={X:.3f}, y={Y:.3f}, z={Z:.3f}"
            )


def main():
    rclpy.init()
    node = StereoDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()