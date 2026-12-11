"""Geometry-gated HSV detector for the three 18 cm competition cubes.

Colored target borders are deliberately rejected: a color match alone is not
considered a cube. A candidate must have a compact, filled, approximately
square silhouette and remain spatially stable for several camera frames.
"""
import math
from collections import defaultdict

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cube_size_m', 0.18)
        self.declare_parameter('horizontal_fov', 1.04719755)
        self.declare_parameter('camera_forward_offset', 0.02)
        self.declare_parameter('camera_pitch_rad', 0.35)
        self.declare_parameter('min_contour_area_px', 220.0)
        self.declare_parameter('min_bbox_side_px', 16)
        self.declare_parameter('min_fill_ratio', 0.48)
        self.declare_parameter('min_solidity', 0.82)
        self.declare_parameter('stable_frames', 3)
        self.declare_parameter('stable_center_px', 32.0)
        self.bridge = CvBridge()
        self.fx = self.fy = None
        self.cx = self.cy = None
        self.image_width = 640
        self.stability = defaultdict(int)
        self.last_centres = {}
        self.pubs = {
            c: self.create_publisher(PointStamped, f'/detections/{c}', 10)
            for c in ('red', 'green', 'blue')
        }
        self.debug_pub = self.create_publisher(Image, '/camera/detections/debug', 2)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._camera_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._image, 10)
        self.get_logger().info(
            'Cube detector ready: HSV + compact-shape filtering + 3-frame confirmation; '
            'debug image: /camera/detections/debug'
        )

    def _camera_info(self, msg):
        if msg.k[0] > 1.0 and msg.k[4] > 1.0:
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])
            self.image_width = int(msg.width)

    @staticmethod
    def _threshold(hsv, color):
        if color == 'red':
            a = cv2.inRange(hsv, np.array([0, 100, 55]), np.array([12, 255, 255]))
            b = cv2.inRange(hsv, np.array([168, 100, 55]), np.array([180, 255, 255]))
            return cv2.bitwise_or(a, b)
        if color == 'green':
            return cv2.inRange(hsv, np.array([38, 85, 55]), np.array([88, 255, 255]))
        return cv2.inRange(hsv, np.array([100, 95, 55]), np.array([132, 255, 255]))

    def _camera_model(self, width, height):
        if self.fx is None:
            fov = float(self.get_parameter('horizontal_fov').value)
            self.fx = (width / 2.0) / math.tan(fov / 2.0)
            self.fy = self.fx
            self.cx, self.cy = width / 2.0, height / 2.0

    def _cube_candidate(self, mask):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = float(self.get_parameter('min_contour_area_px').value)
        min_side = int(self.get_parameter('min_bbox_side_px').value)
        min_fill = float(self.get_parameter('min_fill_ratio').value)
        min_solidity = float(self.get_parameter('min_solidity').value)
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if min(bw, bh) < min_side:
                continue
            ratio = bw / float(max(1, bh))
            # Projected cube faces are compact; target borders/lines are long and thin.
            if not 0.55 <= ratio <= 1.65:
                continue
            fill = area / float(max(1, bw * bh))
            hull_area = cv2.contourArea(cv2.convexHull(contour))
            solidity = area / float(max(1.0, hull_area))
            if fill < min_fill or solidity < min_solidity:
                continue
            # Reject broad patches that occupy a substantial part of the image.
            if bw > self.image_width * 0.35 or bh > 240:
                continue
            # Prefer compact, filled shapes, not simply the largest colored region.
            score = area * fill * solidity / (1.0 + abs(math.log(max(ratio, 1e-3))))
            candidates.append((score, x, y, bw, bh, contour))
        return max(candidates, key=lambda c: c[0]) if candidates else None

    def _image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'Image conversion failed: {exc}')
            return
        h, w = frame.shape[:2]
        self._camera_model(w, h)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        debug = frame.copy()
        kernel = np.ones((3, 3), np.uint8)
        stable_needed = int(self.get_parameter('stable_frames').value)
        max_shift = float(self.get_parameter('stable_center_px').value)

        for color in ('red', 'green', 'blue'):
            mask = self._threshold(hsv, color)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            candidate = self._cube_candidate(mask)
            if candidate is None:
                self.stability[color] = 0
                self.last_centres.pop(color, None)
                continue
            _, x, y, bw, bh, contour = candidate
            u, v = x + bw / 2.0, y + bh / 2.0
            previous = self.last_centres.get(color)
            if previous is not None and math.hypot(u - previous[0], v - previous[1]) <= max_shift:
                self.stability[color] += 1
            else:
                self.stability[color] = 1
            self.last_centres[color] = (u, v)
            cv2.rectangle(debug, (x, y), (x + bw, y + bh),
                          {'red': (0, 0, 255), 'green': (0, 255, 0), 'blue': (255, 0, 0)}[color], 2)
            cv2.putText(debug, f'{color} {self.stability[color]}/{stable_needed}',
                        (x, max(18, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1, cv2.LINE_AA)
            if self.stability[color] < stable_needed:
                continue

            cube_size = float(self.get_parameter('cube_size_m').value)
            # Width-based pinhole estimate is robust for the visible front face.
            depth = self.fx * cube_size / float(max(1, bw))
            if not 0.18 <= depth <= 2.5:
                self.stability[color] = 0
                continue
            pitch = float(self.get_parameter('camera_pitch_rad').value)
            x_forward = float(self.get_parameter('camera_forward_offset').value) + depth * math.cos(pitch)
            y_left = -(u - self.cx) * depth / self.fx
            out = PointStamped()
            out.header.stamp = (msg.header.stamp if msg.header.stamp.sec or msg.header.stamp.nanosec
                                else self.get_clock().now().to_msg())
            out.header.frame_id = 'base_link'
            out.point.x = float(x_forward)
            out.point.y = float(y_left)
            out.point.z = 0.0
            self.pubs[color].publish(out)

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)
        except Exception as exc:
            self.get_logger().debug(f'Debug image publish failed: {exc}')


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
