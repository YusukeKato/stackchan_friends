"""Reflect robot odometry on StackChan's face."""

from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def expression(linear, angular):
    if abs(linear) > 0.01 or abs(angular) > 0.1:
        return 'happy'
    return 'neutral'


class MotionFace(Node):
    def __init__(self, node_name='motion_face'):
        super().__init__(node_name)
        self.face = self.create_publisher(String, 'stackchan/face/expression', 1)
        self.last_update = None
        self.current = None
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.2, self.check_timeout)

    def on_odom(self, msg):
        self.last_update = monotonic()
        velocity = msg.twist.twist
        self.show(expression(velocity.linear.x, velocity.angular.z))

    def check_timeout(self):
        if self.last_update is not None and monotonic() - self.last_update >= 1.0:
            self.show('neutral')

    def show(self, value):
        if value != self.current and self.face.get_subscription_count():
            self.face.publish(String(data=value))
            self.current = value


def main(args=None, *, node_name='motion_face'):
    rclpy.init(args=args)
    node = MotionFace(node_name)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
