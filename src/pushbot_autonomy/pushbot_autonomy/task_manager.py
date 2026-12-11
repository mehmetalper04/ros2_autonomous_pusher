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
    """Navigate behind each cube, then push it into its matching target region."""

    # All task waypoints below are written in the competition-world frame.
    # At task start, the robot must still be at the prescribed world pose.
    WORLD_START_POSE = (-2.4, -1.4, 0.0)
    TASK_TIME_LIMIT_SEC = 8.0 * 60.0
    GOAL_HALF_SIZE_M = 0.30
    CUBE_HALF_SIZE_M = 0.09
    DELIVERY_MARGIN_M = 0.01

    CUBES = {
        # Green is cleared first because its starting point occupies the blue cube's corridor.
        # Red/blue move through the centre opening only as far as x=1.50, then turn in the right bay.
        'green': {
            'start': (-1.6, 0.0),
            'route': [(2.35, 0.0)],
        },
        'blue': {
            'start': (-1.6, -1.2),
            'route': [(-1.6, 0.0), (1.50, 0.0), (1.50, -1.2), (2.35, -1.2)],
        },
        'red': {
            'start': (-1.6, 1.2),
            'route': [(-1.6, 0.0), (1.50, 0.0), (1.50, 1.2), (2.35, 1.2)],
        },
    }

    def __init__(self):
        super().__init__('cube_task_manager')
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # The command mux gives this task channel priority while it is fresh,
        # then sends the selected command directly to Gazebo DiffDrive on /cmd_vel.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_task', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest = {}
        self.latest_lock = threading.Lock()

        self.mission_deadline = None
        self.world_to_map_yaw = 0.0
        self.world_to_map_tx = 0.0
        self.world_to_map_ty = 0.0
        self.transform_ready = False

        for color in self.CUBES:
            self.create_subscription(
                PointStamped,
                f'/detections/{color}',
                lambda msg, c=color: self._on_detection(c, msg),
                10,
            )
        self.get_logger().info(
            'Task manager ready. Start it only after Nav2 localization is active '
            'and the robot is at the competition start pose.'
        )

    def _on_detection(self, color, msg):
        with self.latest_lock:
            self.latest[color] = (msg, time.monotonic())

    @staticmethod
    def _wrap(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _remaining_time(self):
        if self.mission_deadline is None:
            return self.TASK_TIME_LIMIT_SEC
        return max(0.0, self.mission_deadline - time.monotonic())

    def _world_to_map_point(self, x, y):
        c = math.cos(self.world_to_map_yaw)
        s = math.sin(self.world_to_map_yaw)
        return (
            c * x - s * y + self.world_to_map_tx,
            s * x + c * y + self.world_to_map_ty,
        )

    def _world_to_map_vector(self, x, y):
        c = math.cos(self.world_to_map_yaw)
        s = math.sin(self.world_to_map_yaw)
        return (c * x - s * y, s * x + c * y)

    def _navigate_world(self, x, y, yaw, timeout=100.0):
        map_x, map_y = self._world_to_map_point(x, y)
        map_yaw = self._wrap(yaw + self.world_to_map_yaw)
        return self._navigate(map_x, map_y, map_yaw, timeout=timeout)

    def _calibrate_world_to_map(self, timeout=12.0):
        """Align competition-world coordinates to the currently localized map frame.

        SLAM Toolbox maps normally place the robot's pose at mapping start near
        (0, 0), whereas the supplied reference map uses Gazebo world coordinates.
        Deriving the rigid 2-D transform from the known competition start pose
        supports both map types without assuming their origins are identical.
        """
        end = time.monotonic() + min(timeout, self._remaining_time())
        world_x, world_y, world_yaw = self.WORLD_START_POSE
        last_error = None
        while rclpy.ok() and time.monotonic() < end:
            try:
                map_x, map_y, map_yaw = self._robot_pose()
                self.world_to_map_yaw = self._wrap(map_yaw - world_yaw)
                c = math.cos(self.world_to_map_yaw)
                s = math.sin(self.world_to_map_yaw)
                self.world_to_map_tx = map_x - (c * world_x - s * world_y)
                self.world_to_map_ty = map_y - (s * world_x + c * world_y)
                self.transform_ready = True
                self.get_logger().info(
                    'World→map kalibrasyonu: tx=%.3f, ty=%.3f, yaw=%.3f rad '
                    '(robot map pose %.3f, %.3f, %.3f).'
                    % (self.world_to_map_tx, self.world_to_map_ty,
                       self.world_to_map_yaw, map_x, map_y, map_yaw)
                )
                return True
            except TransformException as exc:
                last_error = exc
                time.sleep(0.15)
        self.get_logger().error(
            'map→base_link TF alınamadı; görev güvenli biçimde başlatılmadı. '
            f'Son TF hatası: {last_error}'
        )
        return False

    def _get_cube_map(self, color, max_age=0.8):
        with self.latest_lock:
            item = self.latest.get(color)
        if item is None or (time.monotonic() - item[1]) > max_age:
            return None
        msg = PointStamped()
        msg.header = item[0].header
        msg.point = item[0].point
        try:
            return self.tf_buffer.transform(
                msg, 'map', timeout=Duration(seconds=0.25)
            )
        except TransformException as exc:
            self.get_logger().debug(f'TF for {color} unavailable: {exc}')
            return None

    def _robot_pose(self):
        tf = self.tf_buffer.lookup_transform(
            'map', 'base_link', Time(), timeout=Duration(seconds=0.4)
        )
        return (
            tf.transform.translation.x,
            tf.transform.translation.y,
            self._yaw(tf.transform.rotation),
        )

    def _stop(self):
        zero = Twist()
        for _ in range(4):
            self.cmd_pub.publish(zero)
            time.sleep(0.04)

    def _navigate(self, x, y, yaw, timeout=100.0):
        remaining = self._remaining_time()
        if remaining <= 0.0:
            self.get_logger().warning('Sekiz dakikalık görev süresi doldu.')
            return False
        server_wait = min(5.0, remaining)
        if not self.nav.wait_for_server(timeout_sec=server_wait):
            self.get_logger().error(
                'Nav2 navigate_to_pose action server bulunamadı. '
                'Önce run_navigation.sh çalıştırın.'
            )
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

        def on_goal_response(done_future):
            try:
                state['handle'] = done_future.result()
            except Exception as exc:  # keep the worker thread from hanging on a failed future
                state['error'] = exc
            finally:
                accepted_event.set()

        future.add_done_callback(on_goal_response)
        if not accepted_event.wait(timeout=min(10.0, self._remaining_time())):
            self.get_logger().error('Nav2 hedef kabul yanıtı zaman aşımına uğradı.')
            return False
        handle = state.get('handle')
        if handle is None:
            self.get_logger().error(f'Nav2 hedef yanıtı alınamadı: {state.get("error")}')
            return False
        if not handle.accepted:
            self.get_logger().warning('Nav2 hedefi reddetti.')
            return False

        result_event = threading.Event()
        future_result = handle.get_result_async()

        def on_result(done_future):
            try:
                state['result'] = done_future.result()
            except Exception as exc:
                state['result_error'] = exc
            finally:
                result_event.set()

        future_result.add_done_callback(on_result)
        wait_time = min(timeout, self._remaining_time())
        if wait_time <= 0.0 or not result_event.wait(timeout=wait_time):
            self.get_logger().warning('Navigasyon zaman aşımına uğradı; hedef iptal ediliyor.')
            handle.cancel_goal_async()
            return False
        result = state.get('result')
        if result is None:
            self.get_logger().error(f'Nav2 sonuç hatası: {state.get("result_error")}')
            return False
        return result.status == GoalStatus.STATUS_SUCCEEDED

    def _wait_detection(self, color, timeout=8.0):
        end = time.monotonic() + min(timeout, self._remaining_time())
        while rclpy.ok() and time.monotonic() < end:
            point = self._get_cube_map(color, max_age=1.0)
            if point is not None:
                return point
            time.sleep(0.1)
        return None

    def _inside_goal_region(self, cube_point, goal_center):
        # A 0.18 m cube must fit completely inside the 0.60 m square:
        # |centre offset| <= 0.30 - 0.09. Keep a 1 cm safety margin.
        allowed = (
            self.GOAL_HALF_SIZE_M - self.CUBE_HALF_SIZE_M
            - self.DELIVERY_MARGIN_M
        )
        return (
            abs(cube_point.point.x - goal_center[0]) <= allowed
            and abs(cube_point.point.y - goal_center[1]) <= allowed
        )

    def _verify_delivery(self, color, goal_center, timeout=4.0):
        """Require three fresh camera detections inside the complete-cube goal bounds."""
        end = time.monotonic() + min(timeout, self._remaining_time())
        consecutive = 0
        last_stamp = None
        while rclpy.ok() and time.monotonic() < end:
            cube = self._get_cube_map(color, max_age=0.55)
            if cube is None:
                consecutive = 0
            else:
                stamp = (cube.header.stamp.sec, cube.header.stamp.nanosec)
                if stamp != last_stamp:
                    last_stamp = stamp
                    if self._inside_goal_region(cube, goal_center):
                        consecutive += 1
                        if consecutive >= 3:
                            self.get_logger().info(
                                f'{color.upper()}: küpün tamamı hedef bölgesinde '
                                '3 taze kamera ölçümüyle doğrulandı.'
                            )
                            return True
                    else:
                        consecutive = 0
            time.sleep(0.08)
        self.get_logger().warning(
            f'{color.upper()}: küpün tamamının hedef içinde olduğu kamera ile doğrulanamadı.'
        )
        return False

    def _push_segment(self, color, target, direction, goal_center=None,
                      max_duration=100.0):
        dx, dy = direction
        length = math.hypot(dx, dy)
        if length < 1e-6:
            return True
        dx, dy = dx / length, dy / length
        yaw_goal = math.atan2(dy, dx)
        self.get_logger().info(
            f'{color}: itme ayağı hedefi ({target[0]:.2f}, {target[1]:.2f}) map'
        )
        start_time = time.monotonic()
        segment_deadline = start_time + min(max_duration, self._remaining_time())
        last_seen = start_time
        while rclpy.ok() and time.monotonic() < segment_deadline and self._remaining_time() > 0.0:
            cube = self._get_cube_map(color, max_age=0.65)
            if cube is None:
                self._stop()
                if (time.monotonic() - last_seen) > 4.0:
                    self.get_logger().warning(
                        f'{color}: kamera algılaması kayboldu; itme durduruldu.'
                    )
                    return False
                time.sleep(0.08)
                continue

            last_seen = time.monotonic()
            cx, cy = cube.point.x, cube.point.y
            remaining = (target[0] - cx) * dx + (target[1] - cy) * dy
            cross_track = -(cx - target[0]) * dy + (cy - target[1]) * dx

            if goal_center is not None:
                segment_complete = self._inside_goal_region(cube, goal_center)
            else:
                segment_complete = remaining <= 0.07 and abs(cross_track) <= 0.20

            if segment_complete:
                self._stop()
                self.get_logger().info(
                    f'{color}: itme ayağı durduruldu (kalan {remaining:.2f} m).'
                )
                return True

            try:
                _, _, robot_yaw = self._robot_pose()
            except TransformException:
                self._stop()
                time.sleep(0.1)
                continue

            yaw_error = self._wrap(yaw_goal - robot_yaw)
            cmd = Twist()
            cmd.linear.x = 0.075
            cmd.angular.z = max(-0.22, min(0.22, 1.1 * yaw_error))
            self.cmd_pub.publish(cmd)
            time.sleep(0.06)

        self._stop()
        if self._remaining_time() <= 0.0:
            self.get_logger().warning('Sekiz dakikalık görev süresi itme sırasında doldu.')
        else:
            self.get_logger().warning(f'{color}: itme ayağı süre sınırında tamamlanamadı.')
        return False

    def execute(self):
        self.mission_deadline = time.monotonic() + self.TASK_TIME_LIMIT_SEC
        self.get_logger().info(
            'Otonom görev başlıyor: yeşil → mavi → kırmızı. '
            'Toplam görev süresi 480 saniye.'
        )

        if not self._calibrate_world_to_map():
            self._stop()
            return

        delivered = []
        for color, spec in self.CUBES.items():
            if self._remaining_time() <= 0.0:
                break

            cube_est_world = spec['start']
            route_world = spec['route']
            for seg_index, target_world in enumerate(route_world):
                if self._remaining_time() <= 0.0:
                    break

                vx_world = target_world[0] - cube_est_world[0]
                vy_world = target_world[1] - cube_est_world[1]
                norm = math.hypot(vx_world, vy_world)
                if norm < 1e-4:
                    cube_est_world = target_world
                    continue

                dir_x_world = vx_world / norm
                dir_y_world = vy_world / norm
                dir_x_map, dir_y_map = self._world_to_map_vector(
                    dir_x_world, dir_y_world
                )
                direction_map = (dir_x_map, dir_y_map)

                # The eastbound pushes start at x=1.50, close to the x=0.90 divider.
                # A 0.30 m stand-off keeps the robot chassis east of that divider.
                approach_distance = (
                    0.30
                    if abs(cube_est_world[0] - 1.50) < 0.02
                    and abs(target_world[0] - 2.35) < 0.02
                    else 0.39
                )
                approach_x_world = cube_est_world[0] - dir_x_world * approach_distance
                approach_y_world = cube_est_world[1] - dir_y_world * approach_distance
                yaw_world = math.atan2(dir_y_world, dir_x_world)

                # First reach a lateral staging pose, then approach from behind.
                side_x_world, side_y_world = -dir_y_world, dir_x_world
                stage_x_world = approach_x_world + side_x_world * 0.50
                stage_y_world = approach_y_world + side_y_world * 0.50

                # Explicit transit waypoints avoid routing through low cubes that
                # are intentionally below the LiDAR scan plane.
                if color == 'blue' and seg_index == 0:
                    if not self._navigate_world(-2.30, 0.0, yaw_world):
                        self.get_logger().warning('Mavi: orta koridor geçiş noktası başarısız.')
                        break
                    stage_x_world, stage_y_world = -2.30, -1.59
                elif color == 'red' and seg_index == 0:
                    if not self._navigate_world(1.50, -0.35, yaw_world):
                        self.get_logger().warning('Kırmızı: sağ bölme geçiş noktası başarısız.')
                        break
                    if not self._navigate_world(-0.70, -0.35, yaw_world):
                        self.get_logger().warning('Kırmızı: orta geçit geçiş noktası başarısız.')
                        break
                elif color == 'red' and seg_index == 2:
                    # Enter the upper right bay at x=1.50, keeping the robot rear
                    # clear of the x=0.90 wall.
                    stage_x_world = approach_x_world
                    stage_y_world = approach_y_world - 0.50

                self.get_logger().info(
                    f'{color}: hazırlık ({stage_x_world:.2f}, {stage_y_world:.2f}), '
                    f'yaklaşma ({approach_x_world:.2f}, {approach_y_world:.2f}) world'
                )
                if not self._navigate_world(stage_x_world, stage_y_world, yaw_world):
                    self.get_logger().warning(
                        f'{color}: Nav2 hazırlık pozuna ulaşamadı; küp atlanıyor.'
                    )
                    break
                if not self._navigate_world(approach_x_world, approach_y_world, yaw_world):
                    self.get_logger().warning(
                        f'{color}: Nav2 yaklaşma başarısız; küp atlanıyor.'
                    )
                    break

                observed = self._wait_detection(color, timeout=8.0)
                if observed is None:
                    self.get_logger().warning(
                        f'{color}: kamera küpü bulamadı; güvenli biçimde atlanıyor.'
                    )
                    break

                # Refine the Nav2 approach using the camera's cube position.
                # Keep the same stand-off selected for this segment (including 0.30 m).
                corrected_x = observed.point.x - dir_x_map * approach_distance
                corrected_y = observed.point.y - dir_y_map * approach_distance
                yaw_map = self._wrap(yaw_world + self.world_to_map_yaw)
                try:
                    robot_x, robot_y, robot_yaw = self._robot_pose()
                    needs_correction = (
                        math.hypot(robot_x - corrected_x, robot_y - corrected_y) > 0.16
                        or abs(self._wrap(yaw_map - robot_yaw)) > 0.25
                    )
                    if needs_correction and not self._navigate(
                        corrected_x, corrected_y, yaw_map
                    ):
                        self.get_logger().warning(
                            f'{color}: kamera düzeltmeli yaklaşma başarısız.'
                        )
                        break
                except TransformException as exc:
                    self.get_logger().warning(
                        f'{color}: robot pozu okunamadı; itme yapılmayacak: {exc}'
                    )
                    break

                target_map = self._world_to_map_point(*target_world)
                is_final_segment = seg_index == len(route_world) - 1
                goal_center = target_map if is_final_segment else None
                if not self._push_segment(
                    color,
                    target_map,
                    direction_map,
                    goal_center=goal_center,
                ):
                    break

                cube_est_world = target_world
            else:
                # Route completion alone is not delivery. Confirm the actual cube
                # centre repeatedly inside the target's full-cube containment bounds.
                if self._remaining_time() > 0.0:
                    goal_center = self._world_to_map_point(*route_world[-1])
                    if self._verify_delivery(color, goal_center):
                        delivered.append(color)
                        self.get_logger().info(f'{color.upper()} teslimatı doğrulandı.')
                        continue

            self.get_logger().warning(
                f'{color.upper()} görevi doğrulanamadı veya tamamlanamadı.'
            )

        self._stop()
        remaining = self._remaining_time()
        self.get_logger().info(
            f'Görev sonu: {len(delivered)}/3 küp tamamlandı: '
            f'{", ".join(delivered) if delivered else "yok"}. '
            f'Kalan süre: {remaining:.1f} s.'
        )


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
