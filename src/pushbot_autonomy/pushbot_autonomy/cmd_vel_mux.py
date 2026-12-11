import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CommandVelocityMux(Node):
    """Arbitrate Nav2 and task-pushing commands for the differential drive.

    Task commands have priority while fresh. Otherwise fresh Nav2 commands
    are forwarded. The output goes directly to the Gazebo /cmd_vel input. The fixed
    pusher is part of the footprint; no Collision Monitor layer is placed
    between the task controller and the simulated drive.
    """

    def __init__(self):
        super().__init__('cmd_vel_mux')
        self.declare_parameter('nav_timeout_sec', 0.50)
        self.declare_parameter('task_timeout_sec', 0.35)
        self.declare_parameter('nav_raw_timeout_sec', 0.30)
        self.declare_parameter('publish_rate_hz', 50.0)

        self._lock = threading.Lock()
        self._nav_msg = None
        self._task_msg = None
        self._nav_raw_msg = None
        self._nav_stamp = 0.0
        self._nav_raw_stamp = 0.0
        self._task_stamp = 0.0

        self.create_subscription(Twist, '/cmd_vel_smoothed', self._on_nav, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_nav_raw, 10)
        self.create_subscription(Twist, '/cmd_vel_task', self._on_task, 10)
        self._publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        rate = max(10.0, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_selected)
        self.get_logger().info(
            'Velocity mux ready: task commands take priority over Nav2 while fresh; '
            'output is /cmd_vel (Gazebo differential-drive input).'
        )

    def _on_nav(self, msg):
        with self._lock:
            self._nav_msg = msg
            self._nav_stamp = time.monotonic()

    def _on_nav_raw(self, msg):
        with self._lock:
            self._nav_raw_msg = msg
            self._nav_raw_stamp = time.monotonic()

    def _on_task(self, msg):
        with self._lock:
            self._task_msg = msg
            self._task_stamp = time.monotonic()

    def _publish_selected(self):
        now = time.monotonic()
        nav_timeout = float(self.get_parameter('nav_timeout_sec').value)
        task_timeout = float(self.get_parameter('task_timeout_sec').value)
        raw_timeout = float(self.get_parameter('nav_raw_timeout_sec').value)
        with self._lock:
            task = self._task_msg if now - self._task_stamp <= task_timeout else None
            nav = self._nav_msg if now - self._nav_stamp <= nav_timeout else None
            nav_raw = (self._nav_raw_msg
                       if now - self._nav_raw_stamp <= raw_timeout else None)

        # Task motion wins while fresh; otherwise prefer smoothed Nav2 output.
        # Raw Nav2 is only a fallback if the smoother is not publishing.
        selected = task if task is not None else (nav if nav is not None else nav_raw)
        self._publisher.publish(selected if selected is not None else Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CommandVelocityMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
