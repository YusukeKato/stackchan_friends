"""Announce TurtleBot3 motion through StackChan's VOICEVOX say topic."""

from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def phrase(linear, angular):
    # Prefer translation on curves. Positive yaw turns left in ROS.
    if abs(linear) > 0.01:
        return '前に進むよ' if linear > 0 else 'バックするよ'
    if abs(angular) > 0.1:
        return '左に回るよ' if angular > 0 else '右に回るよ'
    return None


class Announcer:
    """Keep only the latest motion while the speaker is busy."""

    def __init__(self):
        self.last_sample = None
        self.candidate = None
        self.since = 0.0
        self.announced = None
        self.busy_until = 0.0

    def state(self, value, now):
        # Recover even if the final idle message is lost.
        self.busy_until = now if value == 'idle' else now + 10.0

    def update(self, linear, angular, now, connected):
        if self.last_sample is None or now - self.last_sample > 1.0:
            self.candidate = self.announced = None
        self.last_sample = now
        current = phrase(linear, angular)
        if current != self.candidate:
            self.candidate, self.since = current, now
        if now - self.since < 0.15:
            return None
        if current is None:
            self.announced = None
        elif connected and now >= self.busy_until and current != self.announced:
            self.announced = current
            # Allow time for synthesis before the first receiving event.
            self.busy_until = now + 3.0
            return current
        return None


class MotionVoice(Node):
    def __init__(self):
        super().__init__('turtlebot3_motion_voice')
        self.announcer = Announcer()
        self.say = self.create_publisher(String, 'stackchan/talk/say', 1)
        self.create_subscription(String, 'stackchan/talk/state', self.on_state, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)

    def on_state(self, msg):
        self.announcer.state(msg.data, monotonic())

    def on_odom(self, msg):
        velocity = msg.twist.twist
        text = self.announcer.update(
            velocity.linear.x, velocity.angular.z, monotonic(),
            self.say.get_subscription_count() > 0,
        )
        if text:
            self.say.publish(String(data=text))
            self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = MotionVoice()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
