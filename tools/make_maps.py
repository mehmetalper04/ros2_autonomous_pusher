#!/usr/bin/env python3
"""Rasterise the competition world (walls from field_geometry) into Nav2 maps.

Writes two occupancy grids (resolution 0.05 m):
  competition_map.*  map frame origin = robot start pose (what SLAM Toolbox
                     produces when mapping starts at the start pose; AMCL initial
                     pose = (0, 0, 0)).
  reference_map.*    map frame = Gazebo world frame (AMCL initial pose =
                     (-2.4, -1.4, 0)).
These are an idealised equivalent of a SLAM scan of the field. Replace
competition_map.* with your own SLAM Toolbox result (./save_map.sh) if desired.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'pushbot_autonomy'))
from pushbot_autonomy import field_geometry as fg  # noqa: E402

RES = 0.05
OUT = os.path.join(HERE, '..', 'src', 'pushbot_bringup', 'maps')
X0, X1, Y0, Y1 = -3.30, 3.30, -2.30, 2.30   # world-frame raster bounds


def build(shift_x, shift_y, name):
    w = int(round((X1 - X0) / RES))
    h = int(round((Y1 - Y0) / RES))
    img = np.full((h, w), 127, np.uint8)   # unknown (outside the arena)
    xs = X0 + (np.arange(w) + 0.5) * RES
    ys = Y0 + (np.arange(h) + 0.5) * RES
    gx, gy = np.meshgrid(xs, ys)
    inside = (np.abs(gx) < 2.95) & (np.abs(gy) < 1.95)
    img_world = img.copy()
    img_world[inside] = 254
    for cx, cy, sx, sy in fg.WALLS:
        m = (np.abs(gx - cx) <= sx / 2) & (np.abs(gy - cy) <= sy / 2)
        img_world[m] = 0
    img_pgm = np.flipud(img_world)          # PGM row 0 is the top (max y)
    path = os.path.join(OUT, name)
    with open(path + '.pgm', 'wb') as f:
        f.write(b'P5\n# CREATED BY tools/make_maps.py\n%d %d\n255\n' % (w, h))
        f.write(img_pgm.tobytes())
    ox, oy = X0 + shift_x, Y0 + shift_y
    with open(path + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {RES}\n'
                f'origin: [{ox:.3f}, {oy:.3f}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(name, w, h, 'origin', ox, oy)


build(-fg.START_POSE[0], -fg.START_POSE[1], 'competition_map')  # map = world - start
build(0.0, 0.0, 'reference_map')
