"""Announce TurtleBot3 motion through StackChan's VOICEVOX say topic."""

from time import monotonic

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .head import HeadYaw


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
        self.head = HeadYaw(self.declare_parameter('yaw_deg_per_meter', 100.0).value)
        self.joints = self.create_publisher(JointState, 'stackchan/joint_commands', 1)
        self.create_subscription(
            JointState, 'stackchan/joint_states', self.on_joints, qos_profile_sensor_data)
        self.say = self.create_publisher(String, 'stackchan/talk/say', 1)
        self.face = self.create_publisher(String, 'stackchan/face/expression', 1)
        self.smile_until = None
        self.create_timer(0.2, self.check_smile)
        self.create_subscription(String, 'stackchan/talk/state', self.on_state, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)

    def on_state(self, msg):
        now = monotonic()
        self.announcer.state(msg.data, now)
        if msg.data == 'speaking':
            self.face.publish(String(data='happy'))
            self.smile_until = now + 10.0
        elif msg.data == 'idle':
            self.reset_smile()

    def check_smile(self):
        if self.smile_until is not None and monotonic() >= self.smile_until:
            self.reset_smile()

    def reset_smile(self):
        if self.smile_until is not None:
            self.face.publish(String(data='neutral'))
            self.smile_until = None

    def on_joints(self, msg):
        for name, angle in zip(msg.name, msg.position):
            if name == 'yaw_joint':
                self.head.feedback(angle, monotonic())

    def on_odom(self, msg):
        velocity = msg.twist.twist
        now = monotonic()
        yaw = self.head.update(velocity.linear.x, velocity.angular.z, now)
        if yaw is not None:
            self.joints.publish(JointState(name=['yaw_joint'], position=[yaw]))
        text = self.announcer.update(
            velocity.linear.x, velocity.angular.z, now,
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
