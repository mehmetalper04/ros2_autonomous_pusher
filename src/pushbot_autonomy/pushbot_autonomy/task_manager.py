import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # registers PointStamped transforms for tf2


class CubeTaskManager(Node):
    """Navigate behind each cube, then push along collision-safe route segments."""
    CUBES = {
        # Green is cleared first because its starting point occupies the blue cube's corridor.
        # Red/blue move through the centre opening only as far as x=1.50, then turn in the right bay.
        'green': {'start': (-1.6, 0.0),  'route': [(2.35, 0.0)]},
        'blue':  {'start': (-1.6, -1.2), 'route': [(-1.6, 0.0), (1.50, 0.0), (1.50, -1.2), (2.35, -1.2)]},
        'red':   {'start': (-1.6, 1.2),  'route': [(-1.6, 0.0), (1.50, 0.0), (1.50, 1.2), (2.35, 1.2)]},
    }

    def __init__(self):
        super().__init__('cube_task_manager')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest = {}
        self.latest_lock = threading.Lock()
        for color in self.CUBES:
            self.create_subscription(PointStamped, f'/detections/{color}',
                lambda msg, c=color: self._on_detection(c, msg), 10)
        self.get_logger().info('Task manager ready. Waiting for Nav2 and camera detections.')

    def _on_detection(self, color, msg):
        with self.latest_lock:
            self.latest[color] = (msg, time.monotonic())

    @staticmethod
    def _wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _get_cube_map(self, color, max_age=0.8):
        with self.latest_lock:
            item = self.latest.get(color)
        if item is None or (time.monotonic() - item[1]) > max_age:
            return None
        msg = PointStamped()
        msg.header = item[0].header
        msg.point = item[0].point
        try:
            return self.tf_buffer.transform(msg, 'map', timeout=Duration(seconds=0.25))
        except TransformException as exc:
            self.get_logger().debug(f'TF for {color} unavailable: {exc}')
            return None

    def _robot_pose(self):
        tf = self.tf_buffer.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.4))
        return (tf.transform.translation.x, tf.transform.translation.y,
                self._yaw(tf.transform.rotation))

    def _stop(self):
        zero = Twist()
        for _ in range(4):
            self.cmd_pub.publish(zero)
            time.sleep(0.04)

    def _navigate(self, x, y, yaw, timeout=100.0):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Nav2 navigate_to_pose action server bulunamadı. Önce run_navigation.sh çalıştırın.')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        accepted_event = threading.Event()
        state = {}
        future = self.nav.send_goal_async(goal)
        future.add_done_callback(lambda f: (state.setdefault('handle', f.result()), accepted_event.set()))
        if not accepted_event.wait(timeout=10.0) or state.get('handle') is None:
            self.get_logger().error('Nav2 hedefi kabul etmedi veya yanıt vermedi.')
            return False
        handle = state['handle']
        if not handle.accepted:
            self.get_logger().error('Nav2 hedefi reddetti.')
            return False
        result_event = threading.Event()
        future_result = handle.get_result_async()
        future_result.add_done_callback(lambda f: (state.setdefault('result', f.result()), result_event.set()))
        if not result_event.wait(timeout=timeout):
            self.get_logger().warning('Navigasyon zaman aşımına uğradı; hedef iptal ediliyor.')
            handle.cancel_goal_async()
            return False
        result = state.get('result')
        return result is not None and result.status == GoalStatus.STATUS_SUCCEEDED

    def _wait_detection(self, color, timeout=8.0):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            point = self._get_cube_map(color, max_age=1.0)
            if point is not None:
                return point
            time.sleep(0.1)
        return None

    def _push_segment(self, color, target, direction, max_duration=100.0):
        dx, dy = direction
        length = math.hypot(dx, dy)
        if length < 1e-6:
            return True
        dx, dy = dx / length, dy / length
        yaw_goal = math.atan2(dy, dx)
        self.get_logger().info(f'{color}: itme ayağı hedefi ({target[0]:.2f}, {target[1]:.2f})')
        start_time = time.monotonic()
        last_seen = start_time
        while rclpy.ok() and (time.monotonic() - start_time) < max_duration:
            cube = self._get_cube_map(color, max_age=0.65)
            if cube is None:
                self._stop()
                if (time.monotonic() - last_seen) > 4.0:
                    self.get_logger().warning(f'{color}: kamera algılaması kayboldu; itme durduruldu.')
                    return False
                time.sleep(0.08)
                continue
            last_seen = time.monotonic()
            cx, cy = cube.point.x, cube.point.y
            remaining = (target[0] - cx) * dx + (target[1] - cy) * dy
            cross_track = -(cx - target[0]) * dy + (cy - target[1]) * dx
            if remaining <= 0.07 and abs(cross_track) <= 0.20:
                self._stop()
                self.get_logger().info(f'{color}: rota noktası ulaşıldı (kalan {remaining:.2f} m).')
                return True
            try:
                _, _, robot_yaw = self._robot_pose()
            except TransformException:
                self._stop(); time.sleep(0.1); continue
            yaw_error = self._wrap(yaw_goal - robot_yaw)
            cmd = Twist()
            cmd.linear.x = 0.075
            cmd.angular.z = max(-0.22, min(0.22, 1.1 * yaw_error))
            self.cmd_pub.publish(cmd)
            time.sleep(0.06)
        self._stop()
        self.get_logger().warning(f'{color}: itme ayağı süre sınırında tamamlanamadı.')
        return False

    def execute(self):
        self.get_logger().info('Otonom görev başlıyor: yeşil → mavi → kırmızı.')
        delivered = []
        for color, spec in self.CUBES.items():
            cube_est = spec['start']
            for seg_index, target in enumerate(spec['route']):
                vx, vy = target[0] - cube_est[0], target[1] - cube_est[1]
                norm = math.hypot(vx, vy)
                if norm < 1e-4:
                    cube_est = target
                    continue
                direction = (vx / norm, vy / norm)
                # On the final eastward pushes, the cube is only 0.60 m beyond the
                # x=0.90 divider. Use a shorter 0.30 m stand-off so the chassis rear
                # remains to the east of the wall while the fixed pusher reaches the cube.
                approach_distance = 0.30 if (abs(cube_est[0] - 1.50) < 0.02 and
                                             abs(target[0] - 2.35) < 0.02) else 0.39
                approach_x = cube_est[0] - direction[0] * approach_distance
                approach_y = cube_est[1] - direction[1] * approach_distance
                yaw = math.atan2(direction[1], direction[0])
                # First reach a lateral staging pose, then approach from behind. This avoids
                # asking the planner to drive straight through the low cube it cannot see on LiDAR.
                side_x, side_y = -direction[1], direction[0]
                stage_x = approach_x + side_x * 0.50
                stage_y = approach_y + side_y * 0.50
                # Transit waypoints keep the route around cubes that sit below the LiDAR scan plane.
                if color == 'blue' and seg_index == 0:
                    if not self._navigate(-2.30, 0.0, yaw):
                        self.get_logger().warning('Mavi: orta koridor geçiş noktası başarısız.')
                        break
                    stage_x, stage_y = -2.30, -1.59
                elif color == 'red' and seg_index == 0:
                    if not self._navigate(1.50, -0.35, yaw):
                        self.get_logger().warning('Kırmızı: sağ bölme geçiş noktası başarısız.')
                        break
                    if not self._navigate(-0.70, -0.35, yaw):
                        self.get_logger().warning('Kırmızı: orta geçit geçiş noktası başarısız.')
                        break
                elif color == 'red' and seg_index == 2:
                    # Enter the upper right bay at x=1.50 (not x=1.00), keeping
                    # the rear of the 0.40 m chassis clear of the x=0.90 wall.
                    stage_x, stage_y = approach_x, approach_y - 0.50
                self.get_logger().info(f'{color}: hazırlık ({stage_x:.2f}, {stage_y:.2f}), yaklaşma ({approach_x:.2f}, {approach_y:.2f})')
                if not self._navigate(stage_x, stage_y, yaw):
                    self.get_logger().warning(f'{color}: Nav2 hazırlık pozuna ulaşamadı; küp atlanıyor.')
                    break
                if not self._navigate(approach_x, approach_y, yaw):
                    self.get_logger().warning(f'{color}: Nav2 yaklaşma başarısız; küp atlanıyor.')
                    break
                observed = self._wait_detection(color, timeout=8.0)
                if observed is None:
                    self.get_logger().warning(f'{color}: kamera küpü bulamadı; güvenli biçimde atlanıyor.')
                    break
                # Re-centre from the camera estimate, preserving the chosen push direction.
                cube_map = (observed.point.x, observed.point.y)
                corrected_x = cube_map[0] - direction[0] * 0.39
                corrected_y = cube_map[1] - direction[1] * 0.39
                try:
                    robot_x, robot_y, robot_yaw = self._robot_pose()
                    if math.hypot(robot_x - corrected_x, robot_y - corrected_y) > 0.16 or abs(self._wrap(yaw - robot_yaw)) > 0.25:
                        if not self._navigate(corrected_x, corrected_y, yaw):
                            self.get_logger().warning(f'{color}: kamera düzeltmeli yaklaşma başarısız.')
                            break
                except TransformException:
                    pass
                if not self._push_segment(color, target, direction):
                    break
                cube_est = target
            else:
                # All route segments finished; the endpoint is the centre of the matching goal region.
                gx, gy = spec['route'][-1]
                if abs(gx - 2.35) <= 0.30 and abs(gy - {'red':1.2,'green':0.0,'blue':-1.2}[color]) <= 0.30:
                    delivered.append(color)
                    self.get_logger().info(f'{color.upper()} hedef bölgesine taşındı.')
                    continue
            self.get_logger().warning(f'{color.upper()} görevi doğrulanamadı veya tamamlanamadı.')
        self._stop()
        self.get_logger().info(f'Görev sonu: {len(delivered)}/3 küp tamamlandı: {", ".join(delivered) if delivered else "yok"}')


def main(args=None):
    rclpy.init(args=args)
    node = CubeTaskManager()
    worker = threading.Thread(target=node.execute, daemon=True)
    worker.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
