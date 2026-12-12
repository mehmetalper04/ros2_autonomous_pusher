"""Autonomous cube-pushing mission (CSE412/BYM412 competition).

State machine per cube (green -> red -> blue), plan taken from field_geometry.PLAN:

  STAGE      Nav2 to optional waypoints that keep the approach path off the cube
             (the 18 cm cubes are below the 0.25 m LiDAR plane, so Nav2 does not
             see them).
  APPROACH   Nav2 NavigateToPose to the stand-off pose behind the cube.
  REFINE     Camera detection (HSV + 18 cm cube model) corrects the cube position
             if it is within 25 cm of the nominal one; otherwise the nominal
             (fixed-field) position is used.
  ALIGN      Rotate in place to the push direction.
  PUSH       Low-speed closed-loop line following (AMCL pose) until the cube
             centre, estimated from the pusher geometry, reaches the leg target.
  BACK-OFF   Reverse 0.25 m so the next Nav2 manoeuvre cannot hit the cube.
  VERIFY     (best effort) camera confirms the cube is fully inside its goal.

The 8 minute budget is enforced; a cube that cannot be handled is skipped so the
remaining cubes still get their chance.  No manual commands are used.
"""
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped transforms)

from pushbot_autonomy import field_geometry as fg


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CubeTaskManager(Node):
    TASK_TIME_LIMIT_SEC = 8.0 * 60.0
    BACKOFF_M = 0.25
    GOAL_MARGIN_M = 0.02

    def __init__(self):
        super().__init__('cube_task_manager',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('push_speed', 0.12)
        self.declare_parameter('nav_retries', 2)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.clear_clients = [
            self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
            self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap'),
        ]
        # cmd_vel_mux gives this channel priority while it is fresh.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_task', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest = {}
        self.latest_lock = threading.Lock()

        self.deadline = None            # node-clock (sim) seconds
        self.w2m_yaw = 0.0
        self.w2m_tx = 0.0
        self.w2m_ty = 0.0

        for color in fg.ORDER:
            self.create_subscription(
                PointStamped, f'/detections/{color}',
                lambda msg, c=color: self._on_detection(c, msg), 10)
        self.get_logger().info('Task manager ready (waiting for map->base_link).')

    # ---------------------------------------------------------------- utils
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _remaining(self):
        if self.deadline is None:
            return self.TASK_TIME_LIMIT_SEC
        return max(0.0, self.deadline - self._now())

    def _on_detection(self, color, msg):
        with self.latest_lock:
            self.latest[color] = (msg, time.monotonic())

    def _w2m_point(self, x, y):
        c, s = math.cos(self.w2m_yaw), math.sin(self.w2m_yaw)
        return (c * x - s * y + self.w2m_tx, s * x + c * y + self.w2m_ty)

    def _m2w_point(self, x, y):
        c, s = math.cos(-self.w2m_yaw), math.sin(-self.w2m_yaw)
        px, py = x - self.w2m_tx, y - self.w2m_ty
        return (c * px - s * py, s * px + c * py)

    def _robot_pose(self):
        tf = self.tf_buffer.lookup_transform('map', 'base_link', Time(),
                                             timeout=Duration(seconds=0.5))
        t = tf.transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def _pose_or_none(self):
        try:
            return self._robot_pose()
        except TransformException:
            return None

    def _publish(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def _stop(self):
        for _ in range(5):
            self._publish()
            time.sleep(0.04)

    # ------------------------------------------------------------ calibration
    def _calibrate(self, timeout=20.0):
        """Derive the world->map rigid transform from the known start pose."""
        wx, wy, wyaw = fg.START_POSE
        end = time.monotonic() + timeout
        err = None
        while rclpy.ok() and time.monotonic() < end:
            try:
                mx, my, myaw = self._robot_pose()
            except TransformException as exc:
                err = exc
                time.sleep(0.2)
                continue
            self.w2m_yaw = wrap(myaw - wyaw)
            c, s = math.cos(self.w2m_yaw), math.sin(self.w2m_yaw)
            self.w2m_tx = mx - (c * wx - s * wy)
            self.w2m_ty = my - (s * wx + c * wy)
            self.get_logger().info(
                'world->map: t=(%.3f, %.3f) yaw=%.3f (robot map pose %.3f, %.3f, %.3f)'
                % (self.w2m_tx, self.w2m_ty, self.w2m_yaw, mx, my, myaw))
            return True
        self.get_logger().error(f'map->base_link TF unavailable, mission not started: {err}')
        return False

    # -------------------------------------------------------------- detection
    def _cube_map(self, color, max_age=1.0):
        with self.latest_lock:
            item = self.latest.get(color)
        if item is None or time.monotonic() - item[1] > max_age:
            return None
        try:
            pt = self.tf_buffer.transform(item[0], 'map', timeout=Duration(seconds=0.25))
        except TransformException:
            return None
        return pt.point.x, pt.point.y, item[0].header.stamp

    def _observe_cube(self, color, near_world, timeout=3.0, gate=0.25):
        """Return the camera cube position (world frame) if close to near_world."""
        end = time.monotonic() + min(timeout, self._remaining())
        samples = []
        last = None
        while rclpy.ok() and time.monotonic() < end and len(samples) < 5:
            obs = self._cube_map(color, max_age=0.5)
            if obs is not None and (obs[2].sec, obs[2].nanosec) != last:
                last = (obs[2].sec, obs[2].nanosec)
                wx, wy = self._m2w_point(obs[0], obs[1])
                if math.hypot(wx - near_world[0], wy - near_world[1]) <= gate:
                    samples.append((wx, wy))
            time.sleep(0.1)
        if len(samples) < 3:
            return None
        xs = sorted(p[0] for p in samples)
        ys = sorted(p[1] for p in samples)
        return xs[len(xs) // 2], ys[len(ys) // 2]

    # ------------------------------------------------------------- navigation
    def _clear_costmaps(self):
        for client in self.clear_clients:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
        time.sleep(0.3)

    def _navigate_once(self, x, y, yaw, timeout):
        if self._remaining() <= 0.0:
            return False
        if not self.nav.wait_for_server(timeout_sec=min(5.0, self._remaining())):
            self.get_logger().error('navigate_to_pose action server not available.')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'          # stamp 0 -> "latest TF"
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        state = {}
        accepted = threading.Event()
        finished = threading.Event()

        def on_goal(fut):
            try:
                state['handle'] = fut.result()
            except Exception as exc:  # noqa: BLE001
                state['error'] = exc
            accepted.set()

        def on_result(fut):
            try:
                state['result'] = fut.result()
            except Exception as exc:  # noqa: BLE001
                state['error'] = exc
            finished.set()

        self.nav.send_goal_async(goal).add_done_callback(on_goal)
        if not accepted.wait(timeout=10.0):
            self.get_logger().error('Nav2 goal response timed out.')
            return False
        handle = state.get('handle')
        if handle is None or not handle.accepted:
            self.get_logger().warning('Nav2 rejected the goal.')
            return False
        handle.get_result_async().add_done_callback(on_result)
        if not finished.wait(timeout=max(1.0, min(timeout, self._remaining()))):
            self.get_logger().warning('Navigation timed out; cancelling goal.')
            handle.cancel_goal_async()
            time.sleep(0.5)
            return False
        result = state.get('result')
        ok = result is not None and result.status == GoalStatus.STATUS_SUCCEEDED
        if ok:
            time.sleep(0.4)     # let the velocity smoother bring the robot to rest
        return ok

    def _navigate_world(self, x, y, yaw, timeout=70.0):
        mx, my = self._w2m_point(x, y)
        myaw = wrap(yaw + self.w2m_yaw)
        for attempt in range(int(self.get_parameter('nav_retries').value) + 1):
            if self._navigate_once(mx, my, myaw, timeout):
                return True
            if self._remaining() <= 0.0:
                return False
            self.get_logger().warning(
                f'Nav2 goal ({x:.2f},{y:.2f}) failed (attempt {attempt + 1}); clearing costmaps.')
            self._clear_costmaps()
        return False

    # ------------------------------------------------------ open-loop helpers
    def _back_off(self, distance, speed=0.10):
        pose = self._pose_or_none()
        if pose is None:
            return
        x0, y0, _ = pose
        end = time.monotonic() + distance / speed + 4.0
        while rclpy.ok() and time.monotonic() < end and self._remaining() > 0.0:
            pose = self._pose_or_none()
            if pose is not None and math.hypot(pose[0] - x0, pose[1] - y0) >= distance:
                break
            self._publish(-speed, 0.0)
            time.sleep(0.05)
        self._stop()

    def _rotate_to(self, yaw_map, tol=0.04):
        end = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < end and self._remaining() > 0.0:
            pose = self._pose_or_none()
            if pose is None:
                time.sleep(0.05)
                continue
            err = wrap(yaw_map - pose[2])
            if abs(err) < tol:
                break
            w = max(0.12, min(0.6, 1.5 * abs(err)))
            self._publish(0.0, math.copysign(w, err))
            time.sleep(0.05)
        self._stop()

    def _push(self, start_map, target_map, final):
        """Drive along start->target; the cube rides on the pusher after contact."""
        sx, sy = start_map
        dx, dy = target_map[0] - sx, target_map[1] - sy
        length = math.hypot(dx, dy)
        ux, uy = dx / length, dy / length
        yaw_line = math.atan2(uy, ux)
        top_speed = float(self.get_parameter('push_speed').value)
        stop_margin = self.GOAL_MARGIN_M if final else 0.03
        end = time.monotonic() + 2.0 * length / top_speed + 25.0
        last_progress_t = time.monotonic()
        last_progress_s = None
        while rclpy.ok() and time.monotonic() < end and self._remaining() > 0.0:
            pose = self._pose_or_none()
            if pose is None:
                self._stop()
                time.sleep(0.1)
                continue
            x, y, yaw = pose
            along = (x - sx) * ux + (y - sy) * uy             # robot axle along the line
            cross = -(x - sx) * uy + (y - sy) * ux            # + = robot left of the line
            cube_along = max(0.0, along + fg.PUSH_OFFSET)     # 0 until the plate touches
            remaining = length - cube_along
            if remaining <= stop_margin:
                self._stop()
                return True
            # stall detection (wedged against something)
            if last_progress_s is None or abs(along - last_progress_s) > 0.03:
                last_progress_s = along
                last_progress_t = time.monotonic()
            elif time.monotonic() - last_progress_t > 6.0:
                self.get_logger().warning('Push stalled; aborting leg.')
                self._stop()
                return False
            desired = yaw_line - max(-0.35, min(0.35, math.atan2(cross, 0.5)))
            w = max(-0.5, min(0.5, 1.8 * wrap(desired - yaw)))
            v = min(top_speed, 0.05 + 0.8 * remaining)
            if abs(wrap(desired - yaw)) > 0.5:
                v = 0.0
            self._publish(v, w)
            time.sleep(0.05)
        self._stop()
        self.get_logger().warning('Push leg ran out of time.')
        return False

    # ----------------------------------------------------------- cube mission
    def _verify_delivery(self, color):
        """Best effort: camera sees the whole cube inside the goal square."""
        goal = fg.GOAL_CENTER[color]
        hits, last = 0, None
        end = time.monotonic() + min(3.0, self._remaining())
        while rclpy.ok() and time.monotonic() < end:
            obs = self._cube_map(color, max_age=0.5)
            if obs is not None and (obs[2].sec, obs[2].nanosec) != last:
                last = (obs[2].sec, obs[2].nanosec)
                if fg.cube_in_goal(self._m2w_point(obs[0], obs[1]), color, 0.0):
                    hits += 1
                    if hits >= 3:
                        return True
            time.sleep(0.1)
        return False

    def _run_cube(self, color):
        plan = fg.PLAN[color]
        cube = fg.CUBE_START[color]            # current best estimate (world frame)
        legs = plan['legs']
        self.get_logger().info(f'=== {color.upper()} cube: {len(legs)} leg(s), '
                               f'{self._remaining():.0f} s left ===')
        first_leg_dir = fg.leg_geometry(cube, legs[0]['target'], legs[0]['stand_off'])['yaw']

        for sx, sy in plan['stages']:
            if not self._navigate_world(sx, sy, first_leg_dir):
                self.get_logger().warning(f'{color}: staging waypoint failed.')
                return False

        for index, leg in enumerate(legs):
            if self._remaining() <= 0.0:
                return False
            final = index == len(legs) - 1
            target = leg['target']
            g = fg.leg_geometry(cube, target, leg['stand_off'])
            self.get_logger().info(
                f'{color}: leg {index + 1}/{len(legs)} cube ({cube[0]:.2f},{cube[1]:.2f}) -> '
                f'({target[0]:.2f},{target[1]:.2f}), approach ({g["approach"][0]:.2f},'
                f'{g["approach"][1]:.2f}) yaw {math.degrees(g["yaw"]):.0f} deg')
            if not self._navigate_world(g['approach'][0], g['approach'][1], g['yaw']):
                self.get_logger().warning(f'{color}: could not reach the approach pose; skipping.')
                return False

            # REFINE: use the camera if it agrees with the nominal position.
            seen = self._observe_cube(color, cube)
            if seen is not None:
                self.get_logger().info(
                    f'{color}: camera sees cube at ({seen[0]:.2f},{seen[1]:.2f}) '
                    f'(nominal {cube[0]:.2f},{cube[1]:.2f}).')
                if math.hypot(seen[0] - cube[0], seen[1] - cube[1]) > 0.04:
                    cube = seen
                    g = fg.leg_geometry(cube, target, leg['stand_off'])
            else:
                self.get_logger().info(f'{color}: no camera fix, using nominal cube position.')

            pose = self._pose_or_none()
            if pose is None:
                return False
            # If the robot is not on the (refined) push line, re-approach once.
            start_map = self._w2m_point(*cube)
            target_map = self._w2m_point(*target)
            ux, uy = ((target_map[0] - start_map[0]), (target_map[1] - start_map[1]))
            n = math.hypot(ux, uy)
            ux, uy = ux / n, uy / n
            cross = -(pose[0] - start_map[0]) * uy + (pose[1] - start_map[1]) * ux
            if abs(cross) > 0.08:
                self.get_logger().info(f'{color}: off the push line by {cross:.2f} m, re-approaching.')
                if not self._navigate_world(g['approach'][0], g['approach'][1], g['yaw']):
                    return False
            self._rotate_to(wrap(g['yaw'] + self.w2m_yaw))

            if not self._push(start_map, target_map, final):
                self.get_logger().warning(f'{color}: push leg failed.')
                self._back_off(self.BACKOFF_M)
                return False
            cube = target
            self._back_off(self.BACKOFF_M)

        ok = self._verify_delivery(color)
        self.get_logger().info(
            f'{color.upper()} delivered' + (' (camera confirmed).' if ok else
                                            ' (by pose estimate; camera could not confirm).'))
        return True

    def execute(self):
        if not self._calibrate():
            return
        self.deadline = self._now() + self.TASK_TIME_LIMIT_SEC
        self.get_logger().info('Autonomous mission started: green -> red -> blue (480 s).')
        delivered = []
        for color in fg.ORDER:
            if self._remaining() <= 0.0:
                break
            try:
                if self._run_cube(color):
                    delivered.append(color)
                else:
                    self.get_logger().warning(f'{color.upper()}: not completed.')
            except Exception as exc:  # noqa: BLE001  keep the mission alive
                self.get_logger().error(f'{color}: unexpected error: {exc!r}')
                self._stop()
        self._stop()
        self.get_logger().info(
            f'Mission end: {len(delivered)}/3 cubes ({", ".join(delivered) or "none"}); '
            f'time left {self._remaining():.0f} s.')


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
        try:
            node._stop()
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
