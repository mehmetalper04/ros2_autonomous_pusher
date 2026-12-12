#!/usr/bin/env python3
"""Offline kinematic dry-run of task_manager.py (no ROS, no Gazebo).

ROS is stubbed; time is simulated. Nav2 is replaced by an ideal "teleport after
distance/0.25 s" navigator, /cmd_vel_task is integrated as a unicycle, and cubes
are pushed by the pusher plate (simple contact model). Checks that the full
green->red->blue mission finishes inside 480 s with every cube inside its goal
and no cube/robot overlapping a wall.
"""
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pushbot_autonomy'))

# ---------------------------------------------------------------- stubs
class Param:
    def __init__(self, v):
        self.value = v


class FakeLogger:
    def info(self, m): print(f'[{CLOCK.t:6.1f}] {m}')
    warning = error = debug = info


class Clock:
    t = 0.0
    def now(self):
        c = types.SimpleNamespace(nanoseconds=int(self.t * 1e9))
        return c


CLOCK = Clock()


class StubNode:
    def __init__(self, name, parameter_overrides=None):
        self._params = {}

    def declare_parameter(self, n, v):
        self._params[n] = v

    def get_parameter(self, n):
        return Param(self._params[n])

    def get_logger(self): return FakeLogger()
    def get_clock(self): return CLOCK
    def create_publisher(self, *a, **k): return types.SimpleNamespace(publish=self._pub)
    def create_subscription(self, *a, **k): return None
    def create_client(self, *a, **k): return types.SimpleNamespace(service_is_ready=lambda: False)


def mod(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


mod('rclpy', ok=lambda: True)
mod('action_msgs'); mod('action_msgs.msg', GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4))
mod('geometry_msgs'); mod('geometry_msgs.msg', PointStamped=object, PoseStamped=object,
                          Twist=lambda: types.SimpleNamespace(
                              linear=types.SimpleNamespace(x=0.0), angular=types.SimpleNamespace(z=0.0)))
mod('nav2_msgs'); mod('nav2_msgs.action', NavigateToPose=object)
mod('nav2_msgs.srv', ClearEntireCostmap=object)
mod('rclpy.action', ActionClient=lambda *a, **k: None); mod('rclpy.duration', Duration=lambda **k: None)
mod('rclpy.node', Node=StubNode); mod('rclpy.parameter', Parameter=lambda *a, **k: None)
mod('rclpy.time', Time=lambda *a, **k: None)
class TransformException(Exception): pass
mod('tf2_ros', TransformException=TransformException, TransformListener=lambda *a, **k: None, Buffer=lambda *a, **k: None)
mod('tf2_geometry_msgs')

import pushbot_autonomy.task_manager as tm  # noqa: E402
from pushbot_autonomy import field_geometry as fg  # noqa: E402

# ---------------------------------------------------------------- world model
MAP_OFFSET = (2.4, 1.4)         # SLAM map frame = world + offset, same orientation
robot = {'x': -2.4, 'y': -1.4, 'yaw': 0.0, 'v': 0.0, 'w': 0.0}
cubes = {c: list(p) for c, p in fg.CUBE_START.items()}
violations = []


def step(dt):
    robot['yaw'] += robot['w'] * dt
    robot['x'] += robot['v'] * math.cos(robot['yaw']) * dt
    robot['y'] += robot['v'] * math.sin(robot['yaw']) * dt
    # pusher plate contact: cube centre ahead of the plate face
    c, s = math.cos(robot['yaw']), math.sin(robot['yaw'])
    for name, p in cubes.items():
        rx, ry = p[0] - robot['x'], p[1] - robot['y']
        fwd, lat = rx * c + ry * s, -rx * s + ry * c
        if abs(lat) < 0.115 and fg.PLATE_FACE < fwd + 0.09 and fwd - 0.09 < fg.PLATE_FACE + 0.02 and fwd > 0:
            if fwd < fg.PUSH_OFFSET:       # penetrating -> cube moves ahead of the plate
                nf = fg.PUSH_OFFSET
                p[0] = robot['x'] + c * nf - s * lat
                p[1] = robot['y'] + s * nf + c * lat
    if fg.robot_hits_wall(robot['x'], robot['y'], robot['yaw'], 0.0):
        violations.append(('robot-wall', round(CLOCK.t), robot['x'], robot['y']))
    for name, p in cubes.items():
        if fg.cube_hits_wall(p[0], p[1], -0.005):
            violations.append(('cube-wall', name, round(CLOCK.t), p[0], p[1]))


class FakeTime:
    @staticmethod
    def monotonic(): return CLOCK.t
    @staticmethod
    def sleep(d):
        n = max(1, int(d / 0.02))
        for _ in range(n):
            CLOCK.t += d / n
            step(d / n)


tm.time = FakeTime
tm.rclpy.ok = lambda: True


def _pub(self, msg):
    robot['v'], robot['w'] = msg.linear.x, msg.angular.z
tm.StubNode = StubNode
StubNode._pub = _pub


def pose_or_none(self):
    return (robot['x'] + MAP_OFFSET[0], robot['y'] + MAP_OFFSET[1], robot['yaw'])


def robot_pose(self):
    return pose_or_none(self)


def navigate_once(self, x, y, yaw, timeout):
    wx, wy = x - MAP_OFFSET[0], y - MAP_OFFSET[1]
    if fg.robot_hits_wall(wx, wy, yaw, 0.0):
        return False
    dist = math.hypot(wx - robot['x'], wy - robot['y'])
    turn = abs(tm.wrap(yaw - robot['yaw']))
    FakeTime.sleep(dist / 0.25 + turn / 0.8 + 1.0)
    robot.update(x=wx, y=wy, yaw=yaw, v=0.0, w=0.0)
    for name, p in cubes.items():
        if fg.robot_hits_cube(wx, wy, yaw, p):
            violations.append(('nav-pose-overlaps-cube', name, round(CLOCK.t)))
    return True


def observe(self, color, near, timeout=3.0, gate=0.25):
    FakeTime.sleep(0.5)
    p = cubes[color]
    return (p[0], p[1]) if math.hypot(p[0] - near[0], p[1] - near[1]) <= gate else None


tm.CubeTaskManager._pose_or_none = pose_or_none
tm.CubeTaskManager._robot_pose = robot_pose
tm.CubeTaskManager._navigate_once = navigate_once
tm.CubeTaskManager._observe_cube = observe
tm.CubeTaskManager._verify_delivery = lambda self, c: fg.cube_in_goal(cubes[c], c)

node = tm.CubeTaskManager()
node._params.update(push_speed=0.12, nav_retries=2)
node.execute()

print('\nFinal cube positions:')
ok = True
for c in fg.ORDER:
    inside = fg.cube_in_goal(cubes[c], c)
    ok &= inside
    print(f'  {c:5s} ({cubes[c][0]:.2f},{cubes[c][1]:.2f}) goal {fg.GOAL_CENTER[c]} inside={inside}')
print(f'Mission time {CLOCK.t:.0f} s (limit 480).')
if violations:
    print('VIOLATIONS:', violations[:8])
ok &= CLOCK.t <= 480 and not violations
print('MISSION LOGIC OK' if ok else 'MISSION LOGIC FAILED')
sys.exit(0 if ok else 1)
