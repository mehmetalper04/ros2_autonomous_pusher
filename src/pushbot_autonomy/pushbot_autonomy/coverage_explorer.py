
#!/usr/bin/env python3

import math
import heapq
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

from tf2_ros import Buffer, TransformListener, TransformException


class CoverageExplorer(Node):

    def __init__(self):
        super().__init__('coverage_explorer',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])

        self.declare_parameter('linear_speed', 0.18)
        self.declare_parameter('angular_speed', 0.45)
        self.declare_parameter('obstacle_distance', 0.42)
        self.declare_parameter('goal_tolerance', 0.22)
        self.declare_parameter('minimum_frontier_size', 4)
        self.declare_parameter('wall_clearance_m', 0.30)
        self.blocked_cells = set()
        self.done = False
        self.idle_plans = 0

        self.map_data = None
        self.scan = None
        self.path = []
        self.goal = None
        self.last_plan_time = 0.0
        self.last_progress_time = 0.0
        self.last_goal_distance = float('inf')
        self.blocked_since = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.timer = self.create_timer(0.1, self.step)

        self.get_logger().info(
            'Frontier tabanli otonom kesif baslatildi.'
        )

    def map_callback(self, msg):
        self.map_data = msg
        self.path = []
        self.goal = None
        self._inflate_walls()

    def _inflate_walls(self):
        """Mark cells closer than wall_clearance_m to an occupied cell."""
        info = self.map_data.info
        radius = int(math.ceil(
            float(self.get_parameter('wall_clearance_m').value) / info.resolution))
        occupied = [(i % info.width, i // info.width)
                    for i, v in enumerate(self.map_data.data) if v >= 65]
        blocked = set()
        offsets = [(dx, dy) for dx in range(-radius, radius + 1)
                   for dy in range(-radius, radius + 1)
                   if dx * dx + dy * dy <= radius * radius]
        for col, row in occupied:
            for dx, dy in offsets:
                blocked.add((col + dx, row + dy))
        self.blocked_cells = blocked

    def scan_callback(self, msg):
        self.scan = msg

    def publish(self, linear=0.0, angular=0.0):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

    def robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time()
            )

            t = transform.transform.translation
            q = transform.transform.rotation

            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

            yaw = math.atan2(siny, cosy)

            return t.x, t.y, yaw

        except TransformException:
            return None

    def world_to_grid(self, x, y):
        info = self.map_data.info

        ox = info.origin.position.x
        oy = info.origin.position.y

        q = info.origin.orientation

        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        dx = x - ox
        dy = y - oy

        gx = math.cos(origin_yaw) * dx + math.sin(origin_yaw) * dy
        gy = -math.sin(origin_yaw) * dx + math.cos(origin_yaw) * dy

        col = int(gx / info.resolution)
        row = int(gy / info.resolution)

        return col, row

    def grid_to_world(self, col, row):
        info = self.map_data.info

        resolution = info.resolution

        gx = (col + 0.5) * resolution
        gy = (row + 0.5) * resolution

        q = info.origin.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        x = (
            info.origin.position.x
            + math.cos(yaw) * gx
            - math.sin(yaw) * gy
        )

        y = (
            info.origin.position.y
            + math.sin(yaw) * gx
            + math.cos(yaw) * gy
        )

        return x, y

    def is_free(self, col, row):
        info = self.map_data.info

        if not (
            0 <= col < info.width
            and 0 <= row < info.height
        ):
            return False

        value = self.map_data.data[
            row * info.width + col
        ]

        return 0 <= value <= 25

    def is_unknown(self, col, row):
        info = self.map_data.info

        if not (
            0 <= col < info.width
            and 0 <= row < info.height
        ):
            return False

        value = self.map_data.data[
            row * info.width + col
        ]

        return value == -1

    def find_frontiers(self):
        info = self.map_data.info

        width = info.width
        height = info.height

        frontiers = set()

        neighbors = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1)
        ]

        for row in range(height):
            for col in range(width):

                if not self.is_free(col, row):
                    continue

                for dx, dy in neighbors:
                    if self.is_unknown(col + dx, row + dy):
                        frontiers.add((col, row))
                        break

        return frontiers

    def cluster_frontiers(self, frontiers):
        clusters = []
        remaining = set(frontiers)

        directions = [
            (-1, -1), (0, -1), (1, -1),
            (-1, 0),           (1, 0),
            (-1, 1),  (0, 1),  (1, 1)
        ]

        while remaining:
            start = remaining.pop()

            cluster = [start]
            queue = deque([start])

            while queue:
                col, row = queue.popleft()

                for dx, dy in directions:
                    neighbor = (col + dx, row + dy)

                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        cluster.append(neighbor)
                        queue.append(neighbor)

            clusters.append(cluster)

        minimum = int(
            self.get_parameter('minimum_frontier_size').value
        )

        return [
            cluster for cluster in clusters
            if len(cluster) >= minimum
        ]

    def astar(self, start, goal):
        info = self.map_data.info

        width = info.width
        height = info.height

        directions = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, 1.414),
            (1, -1, 1.414),
            (-1, 1, 1.414),
            (-1, -1, 1.414)
        ]

        def heuristic(a, b):
            return math.hypot(
                a[0] - b[0],
                a[1] - b[1]
            )

        open_set = []
        heapq.heappush(
            open_set,
            (heuristic(start, goal), 0.0, start)
        )

        came_from = {}
        cost = {start: 0.0}

        while open_set:
            _, current_cost, current = heapq.heappop(open_set)

            if current == goal:
                path = [current]

                while current in came_from:
                    current = came_from[current]
                    path.append(current)

                path.reverse()
                return path

            if current_cost > cost.get(current, float('inf')):
                continue

            for dx, dy, step_cost in directions:
                nxt = (
                    current[0] + dx,
                    current[1] + dy
                )

                if not self.is_free(*nxt) or (nxt in self.blocked_cells and nxt != goal):
                    continue

                if dx != 0 and dy != 0:
                    if (
                        not self.is_free(current[0] + dx, current[1])
                        or not self.is_free(current[0], current[1] + dy)
                    ):
                        continue

                new_cost = current_cost + step_cost

                if new_cost < cost.get(nxt, float('inf')):
                    cost[nxt] = new_cost
                    came_from[nxt] = current

                    priority = new_cost + heuristic(nxt, goal)

                    heapq.heappush(
                        open_set,
                        (priority, new_cost, nxt)
                    )

        return None

    def select_goal(self, robot_col, robot_row):

        frontiers = self.find_frontiers()

        if not frontiers:
            self.get_logger().info(
                'Kesfedilecek frontier bulunamadi.'
            )
            return None

        clusters = self.cluster_frontiers(frontiers)

        if not clusters:
            return None

        candidates = []

        for cluster in clusters:
            center_col = sum(p[0] for p in cluster) / len(cluster)
            center_row = sum(p[1] for p in cluster) / len(cluster)

            candidates.append(
                sorted(
                    cluster,
                    key=lambda p: (
                        (p[0] - center_col) ** 2
                        + (p[1] - center_row) ** 2
                    )
                )
            )

        candidates.sort(
            key=lambda cluster: min(
                math.hypot(
                    p[0] - robot_col,
                    p[1] - robot_row
                )
                for p in cluster
            )
        )

        start = (robot_col, robot_row)

        for cluster in candidates:
            ordered = sorted(
                cluster,
                key=lambda p: math.hypot(
                    p[0] - robot_col,
                    p[1] - robot_row
                )
            )

            for candidate in ordered[:20]:
                path = self.astar(start, candidate)

                if path and len(path) > 1:
                    self.path = path
                    self.goal = candidate

                    self.get_logger().info(
                        f'Yeni frontier hedefi: {candidate}, '
                        f'yol uzunlugu: {len(path)}'
                    )

                    return candidate

        return None

    def front_distance(self):
        if self.scan is None:
            return 0.0

        values = []

        for i, distance in enumerate(self.scan.ranges):
            angle = (
                self.scan.angle_min
                + i * self.scan.angle_increment
            )

            if abs(angle) < math.radians(20):
                if (
                    math.isfinite(distance)
                    and self.scan.range_min < distance
                ):
                    values.append(distance)

        return min(values) if values else float('inf')

    def step(self):

        if self.map_data is None or self.scan is None:
            self.publish()
            return

        pose = self.robot_pose()

        if pose is None:
            self.publish()
            return

        x, y, yaw = pose

        robot_col, robot_row = self.world_to_grid(x, y)

        info = self.map_data.info

        if not (
            0 <= robot_col < info.width
            and 0 <= robot_row < info.height
        ):
            self.publish()
            return

        now = self.get_clock().now().nanoseconds / 1e9

        if not self.path or now - self.last_plan_time > 8.0:
            result = self.select_goal(robot_col, robot_row)
            self.last_plan_time = now

            if result is None:
                self.publish()
                if self.idle_plans == 0:
                    self.idle_plans = now
                if now - self.idle_plans >= 6.0:
                    self.get_logger().info('Kesif tamamlandi (erisilebilir frontier kalmadi).')
                    self.done = True
                return
            self.idle_plans = 0

        if not self.path:
            self.publish()
            return

        robot_cell = (robot_col, robot_row)

        while len(self.path) > 1:
            wx, wy = self.grid_to_world(*self.path[0])

            if math.hypot(wx - x, wy - y) < 0.18:
                self.path.pop(0)
            else:
                break

        if not self.path:
            self.publish()
            return

        target_col, target_row = self.path[0]

        target_x, target_y = self.grid_to_world(
            target_col,
            target_row
        )

        goal_x, goal_y = self.grid_to_world(*self.goal)

        goal_distance = math.hypot(
            goal_x - x,
            goal_y - y
        )

        tolerance = float(
            self.get_parameter('goal_tolerance').value
        )

        if goal_distance < tolerance:
            self.path = []
            self.goal = None
            self.last_plan_time = 0.0
            self.publish()
            return

        target_angle = math.atan2(
            target_y - y,
            target_x - x
        )

        angle_error = math.atan2(
            math.sin(target_angle - yaw),
            math.cos(target_angle - yaw)
        )

        front = self.front_distance()

        obstacle_distance = float(
            self.get_parameter('obstacle_distance').value
        )

        if front < obstacle_distance:
            self.publish(
                0.0,
                float(self.get_parameter('angular_speed').value)
            )
            return

        if abs(angle_error) > 0.30:
            self.publish(
                0.0,
                max(
                    -0.45,
                    min(
                        0.45,
                        angle_error * 1.5
                    )
                )
            )
            return

        speed = float(
            self.get_parameter('linear_speed').value
        )

        if abs(angle_error) > 0.15:
            speed *= 0.5

        self.publish(
            speed,
            max(-0.3, min(0.3, angle_error))
        )

    def destroy_node(self):
        self.publish()
        super().destroy_node()



def main(args=None):
    rclpy.init(args=args)

    node = CoverageExplorer()

    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)

    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    finally:
        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

