import os
import yaml
import cv2
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy  # type: ignore
from ament_index_python.packages import get_package_share_directory  # type: ignore
from cv_bridge import CvBridge  # type: ignore
from sensor_msgs.msg import Image, CameraInfo  # type: ignore


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')

        # Launch parameters
        self.declare_parameter('camera_device', '')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('topic_name', '/camera/image_raw')
        self.declare_parameter('camera_info_file', '')
        self.declare_parameter('frame_id', '')  # optional, if empty deduced from namespace

        device = self.get_parameter('camera_device').get_parameter_value().string_value
        cam_index = int(self.get_parameter('camera_index').get_parameter_value().integer_value)
        topic_name = self.get_parameter('topic_name').get_parameter_value().string_value
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        if not frame_id:
            ns = self.get_namespace().strip('/') or 'camera'
            frame_id = f'{ns}_optical_frame'
        self.frame_id = frame_id

        # Opening camera
        if device:
            self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            self.get_logger().info(f'Opening camera from device: {device}')
        else:
            self.cap = cv2.VideoCapture(cam_index, cv2.CAP_V4L2)
            self.get_logger().info(f'Opening camera from index: {cam_index}')

        # Config base
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))  # type: ignore
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)

        w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.get_logger().info(f'Camera configured: {w}x{h} @ {fps}fps')

        if not self.cap.isOpened():
            self.get_logger().error('Camera not found!')

        # Publisher with QoS RELIABLE (compatible with image_proc)
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.history = HistoryPolicy.KEEP_LAST

        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, topic_name, qos)
        self.info_pub  = self.create_publisher(CameraInfo, 'camera_info', qos)

        # Load CameraInfo from YAML
        self.camera_info = None
        info_url = self.get_parameter('camera_info_file').get_parameter_value().string_value
        if info_url:
            path = self._resolve_package_url(info_url)
            ci = CameraInfo()
            self._load_camera_info_from_yaml(ci, path)
            self.camera_info = ci
            self.get_logger().info(f'Loaded CameraInfo from: {path}')
        else:
            self.get_logger().warn('No camera_info_file passed. CameraInfo empty.')

        # Timer 30 fps
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

        # --- CLAHE setup ---
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))

    def _resolve_package_url(self, url: str) -> str:
        if url.startswith('package://'):
            pkg, rel = url[len('package://'):].split('/', 1)
            base = get_package_share_directory(pkg)
            return os.path.join(base, rel)
        return url

    def _load_camera_info_from_yaml(self, msg: CameraInfo, yaml_path: str):
        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f)

        msg.width  = int(data.get('image_width',  data.get('width', 0)))
        msg.height = int(data.get('image_height', data.get('height', 0)))
        msg.distortion_model = data.get('distortion_model', 'plumb_bob')

        cm = data.get('camera_matrix', {}).get('data', [])
        dc = data.get('distortion_coefficients', {}).get('data', [])
        rm = data.get('rectification_matrix', {}).get('data', [])
        pm = data.get('projection_matrix', {}).get('data', [])

        if cm: msg.k = cm
        if dc: msg.d = dc
        if rm: msg.r = rm
        if pm: msg.p = pm

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Frame not acquired.')
            return
        
        # ---- CLAHE processing ----
        lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l_eq = self.clahe.apply(l)
        lab_eq = cv2.merge((l_eq, a, b))
        frame_clahe = cv2.cvtColor(lab_eq, cv2.COLOR_LAB2BGR)
        # cv2.imshow("CLAHE", frame_clahe)
        # cv2.waitKey(1)

        # 1) IMAGE with header
        now = self.get_clock().now().to_msg()
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = now
        msg.header.frame_id = self.frame_id
        self.image_pub.publish(msg)

        # 2) CAMERA INFO with the same header
        if self.camera_info is not None:
            ci = self.camera_info
            ci.header.stamp = now
            ci.header.frame_id = self.frame_id
            self.info_pub.publish(ci)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    rclpy.spin(node)
    node.cap.release()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()