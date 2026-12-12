#!/usr/bin/env python3
"""Offline check of color_detector's pixel->floor geometry (no ROS, no Gazebo).

Renders the silhouette of an 18 cm cube through the URDF camera model
(position (-0.06, 0, 0.33 above floor), pitch 0.45 rad, 640x480, 60 deg HFOV)
and verifies that the detector recovers the cube centre in base_link.
"""
import math
import os
import sys
import types

import cv2
import numpy as np

# --- minimal ROS stubs so the module can be imported without a ROS install ---
for name in ('rclpy', 'rclpy.node', 'rclpy.time', 'sensor_msgs', 'sensor_msgs.msg',
             'geometry_msgs', 'geometry_msgs.msg', 'cv_bridge', 'tf2_ros'):
    sys.modules[name] = types.ModuleType(name)
sys.modules['rclpy.node'].Node = object
sys.modules['rclpy.time'].Time = object
for n in ('Image', 'CameraInfo'):
    setattr(sys.modules['sensor_msgs.msg'], n, object)
sys.modules['geometry_msgs.msg'].PointStamped = object
sys.modules['cv_bridge'].CvBridge = object
sys.modules['tf2_ros'].Buffer = object
sys.modules['tf2_ros'].TransformListener = object

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'pushbot_autonomy'))
from pushbot_autonomy import color_detector as cd  # noqa: E402

W, H = 640, 480
FX = (W / 2) / math.tan(1.04719755 / 2)
K = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1.0]])
PITCH = 0.45
CAM_POS = np.array([-0.06, 0.0, 0.28 + 0.05])   # relative to the floor
R = np.array([[math.cos(PITCH), 0, math.sin(PITCH)], [0, 1, 0],
              [-math.sin(PITCH), 0, math.cos(PITCH)]])
OPT_TO_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


class Info:
    k = K.flatten()
    d = np.zeros(5)


def project(p):
    pl = R.T @ (np.asarray(p) - CAM_POS)
    xo, yo, zo = -pl[1], -pl[2], pl[0]
    return FX * xo / zo + W / 2, FX * yo / zo + H / 2, zo


class Param:
    def __init__(self, v):
        self.value = v


class FakeNode:
    _p = {'min_contour_area_px': 240.0, 'cube_size_m': 0.18}

    def get_parameter(self, n):
        return Param(self._p[n])


node = FakeNode()
node._candidate = cd.ColorDetector._candidate.__get__(node)
node._ground_point = cd.ColorDetector._ground_point.__get__(node)
node._geometry = cd.ColorDetector._geometry.__get__(node)
rotation = R @ OPT_TO_LINK

bad = 0
# NOTE: the near bottom edge of a cube resting against the pusher (x = 0.235) is
# below the image, so the detector (rightly) does not report it; the task manager
# uses odometry/AMCL for the final push and the camera only while the cube is
# >= ~0.35 m ahead (e.g. at the approach pose, 0.45 m).
for (cx, cy) in [(0.40, 0.0), (0.46, 0.05), (0.5, 0.0), (0.8, 0.2), (1.2, -0.3),
                 (2.0, 0.0), (2.5, 0.4), (3.0, -0.5)]:
    pts = []
    for dx in (-0.09, 0.09):
        for dy in (-0.09, 0.09):
            for z in (0.0, 0.18):
                u, v, zo = project((cx + dx, cy + dy, z))
                pts.append((u, v))
    pts = np.array(pts, np.float32)
    img = np.zeros((H, W, 3), np.uint8)
    hull = cv2.convexHull(pts).astype(np.int32)
    cv2.fillConvexPoly(img, hull, (20, 20, 230))        # BGR red cube
    cand = node._candidate(img, 'red')
    if cand is None:
        print(f'cube at ({cx:.2f},{cy:.2f}): NOT DETECTED (outside view or rejected)')
        bad += 1
        continue
    res = node._geometry(cand, Info, rotation, CAM_POS)
    if res is None:
        print(f'cube at ({cx:.2f},{cy:.2f}): geometry rejected')
        bad += 1
        continue
    # the detector reports x,y relative to base_link; cube centre truth is in base_link too
    err = math.hypot(res[0] - cx, res[1] - cy)
    flag = 'ok ' if err < 0.06 else 'BAD'
    bad += err >= 0.06
    print(f'{flag} cube ({cx:.2f},{cy:.2f}) -> est ({res[0]:.3f},{res[1]:.3f})  err {err*100:.1f} cm')
print('DETECTOR GEOMETRY OK' if bad == 0 else f'{bad} failure(s)')
sys.exit(1 if bad else 0)
