import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge


class ColorDetector(Node):
    """HSV cube detector. Publishes approximate cube centres in base_link."""
    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cube_size_m', 0.18)
        self.declare_parameter('horizontal_fov', 1.04719755)
        self.declare_parameter('camera_forward_offset', 0.02)
        self.declare_parameter('camera_pitch_rad', 0.35)
        self.bridge = CvBridge()
        self.fx = None
        self.cx = 320.0
        self.image_width = 640
        self.last_log = self.get_clock().now()
        self.pubs = {c: self.create_publisher(PointStamped, f'/detections/{c}', 10)
                     for c in ('red', 'green', 'blue')}
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value, self._camera_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self._image, 10)
        self.get_logger().info('HSV cube detector ready; outputs are PointStamped in base_link.')

    def _camera_info(self, msg: CameraInfo):
        if msg.k[0] > 1.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])
            self.image_width = int(msg.width)

    def _threshold(self, hsv, color):
        if color == 'red':
            m1 = cv2.inRange(hsv, np.array([0, 100, 55]), np.array([12, 255, 255]))
            m2 = cv2.inRange(hsv, np.array([168, 100, 55]), np.array([180, 255, 255]))
            return cv2.bitwise_or(m1, m2)
        if color == 'green':
            return cv2.inRange(hsv, np.array([35, 75, 45]), np.array([92, 255, 255]))
        return cv2.inRange(hsv, np.array([96, 80, 45]), np.array([135, 255, 255]))

    def _image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'Image conversion failed: {exc}')
            return
        h, w = frame.shape[:2]
        if self.fx is None:
            fov = float(self.get_parameter('horizontal_fov').value)
            self.fx = (w / 2.0) / math.tan(fov / 2.0)
            self.cx = w / 2.0
            self.image_width = w
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        kernel = np.ones((5, 5), np.uint8)
        for color in ('red', 'green', 'blue'):
            mask = self._threshold(hsv, color)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            candidates = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < 180:
                    continue
                x, y, bw, bh = cv2.boundingRect(contour)
                ratio = bw / max(float(bh), 1.0)
                if bw < 12 or bw > int(w * 0.82) or not (0.45 <= ratio <= 1.8):
                    continue
                # A nearby 18 cm cube should dominate a far-away colored target pad.
                candidates.append((area, x, y, bw, bh))
            if not candidates:
                continue
            _, x, y, bw, bh = max(candidates, key=lambda item: item[0])
            u = x + bw / 2.0
            cube_size = float(self.get_parameter('cube_size_m').value)
            depth = self.fx * cube_size / max(float(bw), 1.0)
            if not (0.16 <= depth <= 3.5):
                continue
            # Optical x points right; base_link y points left. Correct the camera's fixed downward pitch.
            pitch = float(self.get_parameter('camera_pitch_rad').value)
            x_forward = float(self.get_parameter('camera_forward_offset').value) + depth * math.cos(pitch)
            y_left = -(u - self.cx) * depth / self.fx
            out = PointStamped()
            out.header.stamp = msg.header.stamp if msg.header.stamp.sec or msg.header.stamp.nanosec else self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.point.x = float(x_forward)
            out.point.y = float(y_left)
            out.point.z = 0.0
            self.pubs[color].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
