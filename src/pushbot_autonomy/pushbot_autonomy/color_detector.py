"""Calibrated, geometry-gated detector for 18 cm competition cubes.

Adapted from the supplied robotik reference project's cube_vision/cube_geometry
approach. Color segmentation only proposes candidates; shape and grounded-cube
projection checks must pass before a 3-D point is published.
"""
import math
from itertools import combinations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener


COLORS = {
    'red': ((0, 90, 45), (12, 255, 255)),
    'green': ((35, 75, 40), (90, 255, 255)),
    'blue': ((95, 75, 35), (135, 255, 255)),
}


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-9:
        raise ValueError('invalid camera transform quaternion')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    ], dtype=float)


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cube_size_m', 0.18)
        self.declare_parameter('min_contour_area_px', 240.0)
        self.declare_parameter('stable_frames', 3)
        self.declare_parameter('stable_center_px', 24.0)
        self.bridge = CvBridge()
        self.camera_info = None
        self.info_time = None
        self.stability = {c: 0 for c in COLORS}
        self.last_centres = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pubs = {c: self.create_publisher(PointStamped, f'/detections/{c}', 10)
                     for c in COLORS}
        self.debug_pub = self.create_publisher(Image, '/camera/detections/debug', 2)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._camera_info, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._image, 10)
        self.get_logger().info('Calibrated cube detector ready (HSV + silhouette + 3D geometry).')

    def _camera_info(self, msg):
        k = np.asarray(msg.k, dtype=float).reshape(3, 3)
        if (msg.width > 0 and msg.height > 0 and np.isfinite(k).all()
                and k[0, 0] > 0 and k[1, 1] > 0
                and msg.distortion_model in ('plumb_bob', '')):
            self.camera_info = msg
            self.info_time = self.get_clock().now()

    def _candidate(self, image, color):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        low, high = COLORS[color]
        mask = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        if color == 'red':
            mask |= cv2.inRange(hsv, np.array((170, 90, 45), np.uint8),
                                np.array((179, 255, 255), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        H, W = image.shape[:2]
        for contour in contours:
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            if area < float(self.get_parameter('min_contour_area_px').value) or min(w, h) < 16:
                continue
            clipped = x <= 1 or y <= 1 or x+w >= W-1 or y+h >= H-1
            fill = area / max(1.0, w*h)
            hull_area = cv2.contourArea(cv2.convexHull(contour))
            solidity = area / max(1.0, hull_area)
            aspect = w / float(max(1, h))
            regular = fill >= .53 and solidity >= .83 and .43 <= aspect <= 2.1
            irregular = area >= 600 and fill >= .35 and solidity >= .65 and .30 <= aspect <= 3.0
            if (not clipped and not (regular or irregular)) or (clipped and area < 1000):
                continue
            # A cube must have a substantial visible silhouette, not a long floor stripe.
            if w > W * .55 or h > H * .65:
                continue
            central = mask[y:y+h, x+w//4:x+3*w//4]
            columns = np.flatnonzero(np.any(central, axis=0))
            bottoms = [np.flatnonzero(central[:, col])[-1] + y for col in columns]
            bottom = float(np.percentile(bottoms, 90)) if bottoms else float(y+h-1)
            score = area * fill * solidity / (1.0 + abs(math.log(max(aspect, 1e-3))))
            candidates.append((score, contour, (x, y, w, h), area, fill, solidity,
                               (x+w/2.0, bottom), clipped))
        return max(candidates, key=lambda c: c[0]) if candidates else None

    def _ground_point(self, u, v, info, rotation, translation):
        k = np.asarray(info.k, dtype=float).reshape(3, 3)
        d = np.asarray(info.d, dtype=float)
        if d.size and np.any(np.abs(d) > 1e-12):
            ray_xy = cv2.undistortPoints(np.array([[[u, v]]], np.float64), k, d)[0, 0]
            ray = np.array([ray_xy[0], ray_xy[1], 1.0])
        else:
            ray = np.array([(u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], 1.0])
        direction = rotation @ ray
        if direction[2] >= -1e-5:
            return None
        scale = -translation[2] / direction[2]
        if scale <= 0 or not math.isfinite(scale):
            return None
        return translation + scale * direction

    def _geometry(self, candidate, info, rotation, translation):
        _, contour, (x, y, w, h), area, fill, solidity, contact, clipped = candidate
        # A colored rectangle alone is insufficient: verify that its lower
        # edge projects to the ground and its upper edge is consistent with 18 cm.
        front = self._ground_point(contact[0], contact[1], info, rotation, translation)
        top_ground = self._ground_point(contact[0], y + 1.0, info, rotation, translation)
        if front is None or top_ground is None:
            return None
        size = float(self.get_parameter('cube_size_m').value)
        radial = front[:2] - translation[:2]
        norm = np.linalg.norm(radial)
        if norm < 1e-5:
            return None
        center = front[:2] + (size/2.0) * radial/norm
        # Check observed top edge against projection of a vertical 18 cm cube.
        optical = rotation.T @ (front + np.array([0.0, 0.0, size]) - translation)
        if optical[2] <= 0:
            return None
        projected, _ = cv2.projectPoints(optical.reshape(1,1,3), np.zeros(3),
                                         np.zeros(3), np.asarray(info.k).reshape(3,3),
                                         np.asarray(info.d))
        predicted_top_y = float(projected[0,0,1])
        residual = abs(predicted_top_y - y)
        if residual > max(14.0, 0.20*h):
            return None
        if clipped or fill < .48 or solidity < .78:
            return None
        uncertainty = np.linalg.norm(front[:2]-top_ground[:2])
        if not np.isfinite(center).all() or uncertainty > 0.30:
            return None
        return float(center[0]), float(center[1])

    def _image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'Image conversion failed: {exc}')
            return
        debug = frame.copy()
        info = self.camera_info
        if info is None or self.info_time is None:
            cv2.putText(debug, 'WAITING FOR CAMERA_INFO', (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
            self._publish_debug(debug, msg)
            return
        if (info.width != frame.shape[1] or info.height != frame.shape[0]
                or info.header.frame_id != msg.header.frame_id):
            cv2.putText(debug, 'CAMERA_INFO / IMAGE MISMATCH', (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
            self._publish_debug(debug, msg)
            return
        try:
            tf = self.tf_buffer.lookup_transform('base_link', msg.header.frame_id,
                                                  Time.from_msg(msg.header.stamp))
            rotation = rotation_matrix(tf.transform.rotation)
            # Gazebo's camera sensor may stamp camera_link (ROS body axes:
            # +X forward, +Y left, +Z up) rather than camera_optical_frame
            # (+X right, +Y down, +Z forward). Convert optical image rays.
            if not msg.header.frame_id.endswith('_optical_frame'):
                optical_to_link = np.array([
                    [0.0, 0.0, 1.0],
                    [-1.0, 0.0, 0.0],
                    [0.0, -1.0, 0.0]
                ])
                rotation = rotation @ optical_to_link
            t = tf.transform.translation
            translation = np.array([t.x, t.y, t.z], dtype=float)
        except Exception as exc:
            cv2.putText(debug, 'WAITING FOR CAMERA TF', (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
            self._publish_debug(debug, msg)
            return

        for color in COLORS:
            candidate = self._candidate(frame, color)
            if candidate is None:
                self.stability[color] = 0
                self.last_centres.pop(color, None)
                continue
            _, _, (x,y,w,h), _, _, _, (u,v), _ = candidate
            previous = self.last_centres.get(color)
            if previous and math.hypot(u-previous[0], v-previous[1]) <= float(
                    self.get_parameter('stable_center_px').value):
                self.stability[color] += 1
            else:
                self.stability[color] = 1
            self.last_centres[color] = (u,v)
            point = self._geometry(candidate, info, rotation, translation)
            color_bgr = {'red':(0,0,255), 'green':(0,255,0), 'blue':(255,0,0)}[color]
            label = f'{color} shape {self.stability[color]}'
            cv2.rectangle(debug, (x,y), (x+w,y+h), color_bgr, 2)
            cv2.putText(debug, label, (x,max(18,y-6)), cv2.FONT_HERSHEY_SIMPLEX,
                        .45, color_bgr, 1, cv2.LINE_AA)
            needed = int(self.get_parameter('stable_frames').value)
            if point is None:
                cv2.putText(debug, 'GEOMETRY REJECT', (x,max(36,y+18)),
                            cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
                continue
            if self.stability[color] < needed:
                continue
            out = PointStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = 'base_link'
            out.point.x, out.point.y, out.point.z = point[0], point[1], 0.0
            self.pubs[color].publish(out)
            cv2.putText(debug, 'CONFIRMED', (x,max(36,y+18)),
                        cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
        self._publish_debug(debug, msg)

    def _publish_debug(self, debug, source):
        try:
            out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            out.header = source.header
            self.debug_pub.publish(out)
        except Exception as exc:
            self.get_logger().debug(f'Debug publish failed: {exc}')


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
