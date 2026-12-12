#!/usr/bin/env python3
"""Offline geometric check of the cube-pushing plan (no ROS needed).

Run:  python3 tools/validate_plan.py
Checks, for every leg: cube path vs walls, robot (with pusher) vs walls while
pushing, approach / staging pose vs walls and vs cubes, and final goal bounds.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'pushbot_autonomy'))
from pushbot_autonomy import field_geometry as fg  # noqa: E402

WALL_MARGIN = 0.04
errors = 0


def fail(msg):
    global errors
    errors += 1
    print('  FAIL:', msg)


delivered = {}
pos = dict(fg.CUBE_START)
for color in fg.ORDER:
    plan = fg.PLAN[color]
    print(f'[{color}]')
    cube = fg.CUBE_START[color]
    others = [p for c, p in pos.items() if c != color]
    for sx, sy in plan['stages']:
        for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
            if fg.robot_hits_wall(sx, sy, yaw, WALL_MARGIN):
                fail(f'stage ({sx},{sy}) yaw {yaw:.2f} hits wall')
    for i, leg in enumerate(plan['legs']):
        g = fg.leg_geometry(cube, leg['target'], leg['stand_off'])
        ax, ay = g['approach']
        if fg.robot_hits_wall(ax, ay, g['yaw'], WALL_MARGIN):
            fail(f'leg {i}: approach pose hits wall')
        for other in others:
            if fg.robot_hits_cube(ax, ay, g['yaw'], other):
                fail(f'leg {i}: approach pose overlaps another cube')
        # rotating in place at the approach pose must not touch the pushed cube
        for k in range(36):
            if fg.robot_hits_cube(ax, ay, 2 * math.pi * k / 36, cube):
                fail(f'leg {i}: rotating at approach pose touches cube (angle {k*10} deg)')
                break
        steps = max(2, int(g['length'] / 0.02))
        for k in range(steps + 1):
            t = g['length'] * k / steps
            cx, cy = cube[0] + g['u'][0] * t, cube[1] + g['u'][1] * t
            if fg.cube_hits_wall(cx, cy, 0.01):
                fail(f'leg {i}: cube hits wall at ({cx:.2f},{cy:.2f})')
                break
            bx = cx - g['u'][0] * fg.PUSH_OFFSET
            by = cy - g['u'][1] * fg.PUSH_OFFSET
            if fg.robot_hits_wall(bx, by, g['yaw'], WALL_MARGIN):
                fail(f'leg {i}: robot hits wall while pushing at base ({bx:.2f},{by:.2f})')
                break
            for other in others:
                if fg.robot_hits_cube(bx, by, g['yaw'], other):
                    fail(f'leg {i}: robot hits another cube at base ({bx:.2f},{by:.2f})')
                    break
        print(f'  leg {i}: {cube} -> {leg["target"]}  yaw={math.degrees(g["yaw"]):.1f} deg  '
              f'len={g["length"]:.2f} m  approach=({ax:.2f},{ay:.2f})')
        cube = leg['target']
        pos[color] = cube
    if not fg.cube_in_goal(cube, color, 0.05):
        fail(f'{color}: final cube position {cube} not safely inside its goal')
    else:
        print(f'  final {cube} inside goal (>=5 cm margin)')
print('PLAN OK' if errors == 0 else f'{errors} problem(s)')
sys.exit(1 if errors else 0)
