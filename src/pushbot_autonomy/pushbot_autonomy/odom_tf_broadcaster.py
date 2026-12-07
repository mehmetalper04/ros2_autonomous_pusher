import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTFBroadcaster(Node):
    """Publish odom -> base_link from Gazebo's nav_msgs/Odometry topic."""
    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self._broadcaster = TransformBroadcaster(self)
        self._sub = self.create_subscription(Odometry, '/odom', self._on_odom, 20)

    def _on_odom(self, msg: Odometry):
        tf = TransformStamped()
        tf.header = msg.header
        tf.header.frame_id = msg.header.frame_id or 'odom'
        tf.child_frame_id = msg.child_frame_id or 'base_link'
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self._broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
