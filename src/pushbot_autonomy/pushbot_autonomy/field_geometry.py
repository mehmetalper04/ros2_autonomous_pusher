"""Fixed competition-field geometry (world frame, metres) and robot footprint.

Everything here mirrors worlds/competition_world.sdf and the competition PDF.
It is plain Python (no ROS) so it can be unit-tested and used by the task
manager to sanity-check routes.
"""
import math

START_POSE = (-2.4, -1.4, 0.0)

# (centre_x, centre_y, size_x, size_y) of every 0.10 m thick, 0.50 m high wall.
WALLS = [
    (-3.00, 0.00, 0.10, 4.10),    # west
    (3.00, 0.00, 0.10, 4.10),     # east
    (0.00, -2.00, 6.10, 0.10),    # south
    (0.00, 2.00, 6.10, 0.10),     # north
    (-0.35, -1.275, 0.10, 1.45),  # x=-0.35, y=-2.00..-0.55
    (-0.35, 1.275, 0.10, 1.45),   # x=-0.35, y= 0.55.. 2.00
    (0.90, -1.50, 0.10, 1.00),    # x= 0.90, y=-2.00..-1.00
    (0.90, 1.10, 0.10, 1.80),     # x= 0.90, y= 0.20.. 2.00
]

CUBE_SIZE = 0.18
CUBE_START = {'red': (-1.6, 1.2), 'green': (-1.6, 0.0), 'blue': (-1.6, -1.2)}
GOAL_CENTER = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
GOAL_SIZE = 0.60

# Robot footprint in base_link (x forward). base_link is the wheel-axle midpoint.
FOOT_REAR = -0.28
FOOT_FRONT = 0.215      # pusher wing tips
FOOT_HALF_WIDTH = 0.165  # wheel outer faces
PLATE_FACE = 0.145       # front face of the pusher plate
PUSH_OFFSET = PLATE_FACE + CUBE_SIZE / 2.0  # cube centre ahead of base_link in contact


def footprint_corners(x, y, yaw, margin=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for fx, fy in ((FOOT_FRONT + margin, FOOT_HALF_WIDTH + margin),
                   (FOOT_FRONT + margin, -FOOT_HALF_WIDTH - margin),
                   (FOOT_REAR - margin, -FOOT_HALF_WIDTH - margin),
                   (FOOT_REAR - margin, FOOT_HALF_WIDTH + margin)):
        pts.append((x + c * fx - s * fy, y + s * fx + c * fy))
    return pts


def _sat_overlap(poly_a, poly_b):
    """Separating-axis test for two convex polygons."""
    for poly in (poly_a, poly_b):
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            ax, ay = -(y2 - y1), x2 - x1
            pa = [ax * px + ay * py for px, py in poly_a]
            pb = [ax * px + ay * py for px, py in poly_b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def rect_poly(cx, cy, sx, sy, yaw=0.0, margin=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = sx / 2.0 + margin, sy / 2.0 + margin
    return [(cx + c * a - s * b, cy + s * a + c * b)
            for a, b in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]


def robot_hits_wall(x, y, yaw, margin=0.0):
    poly = footprint_corners(x, y, yaw, margin)
    return any(_sat_overlap(poly, rect_poly(*w)) for w in WALLS)


def cube_hits_wall(x, y, margin=0.0):
    poly = rect_poly(x, y, CUBE_SIZE, CUBE_SIZE, 0.0, margin)
    return any(_sat_overlap(poly, rect_poly(*w)) for w in WALLS)


def robot_hits_cube(x, y, yaw, cube_xy, margin=0.0):
    poly = footprint_corners(x, y, yaw, margin)
    return _sat_overlap(poly, rect_poly(cube_xy[0], cube_xy[1], CUBE_SIZE, CUBE_SIZE))


def cube_in_goal(cube_xy, color, margin=0.0):
    gx, gy = GOAL_CENTER[color]
    allowed = GOAL_SIZE / 2.0 - CUBE_SIZE / 2.0 - margin
    return abs(cube_xy[0] - gx) <= allowed and abs(cube_xy[1] - gy) <= allowed


# --- Push plan -----------------------------------------------------------
# Each cube is pushed along straight legs.  'stand_off' is the distance between
# base_link and the cube centre when the robot waits behind the cube (the cube
# is NOT visible to the LiDAR, so Nav2 treats it as free space).  'stages' are
# world-frame waypoints that keep the approach path away from the cube.
PLAN = {
    'green': {
        'stages': [],
        'legs': [
            {'target': (2.35, -0.10), 'stand_off': 0.45},
        ],
    },
    'red': {
        'stages': [(-1.10, 1.62)],
        'legs': [
            {'target': (-0.55, -0.05), 'stand_off': 0.46},
            {'target': (1.75, -0.10), 'stand_off': 0.45},
            {'target': (2.35, 1.20), 'stand_off': 0.45},
        ],
    },
    'blue': {
        'stages': [(-1.10, -1.62)],
        'legs': [
            {'target': (-0.55, -0.05), 'stand_off': 0.46},
            {'target': (1.75, -0.40), 'stand_off': 0.45},
            {'target': (2.35, -1.20), 'stand_off': 0.45},
        ],
    },
}
ORDER = ('green', 'red', 'blue')


def leg_geometry(start, target, stand_off):
    dx, dy = target[0] - start[0], target[1] - start[1]
    length = math.hypot(dx, dy)
    ux, uy = dx / length, dy / length
    yaw = math.atan2(uy, ux)
    approach = (start[0] - ux * stand_off, start[1] - uy * stand_off)
    return {'u': (ux, uy), 'yaw': yaw, 'length': length, 'approach': approach}
