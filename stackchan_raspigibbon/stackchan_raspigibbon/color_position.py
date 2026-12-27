"""Answer a spoken color query using only frames received after the request."""

from concurrent.futures import ThreadPoolExecutor
import signal
from time import monotonic

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .color_detector import (
    DEFAULT_HSV, DEFAULT_REGIONS, LABELS, POSITIONS, locate, pixel_boxes, preview, regions,
)
from .color_talk import classify, local_stop
from .scene import DEFAULT_COLORS, Scene


def aligned(objects, image, windows):
    """Check each visible centroid against its taught pickup window."""
    for obj, (x0, y0, x1, y1) in zip(objects, pixel_boxes(image, windows), strict=True):
        if obj:
            _, u, v, clipped = obj
            if clipped or not (x0 <= u < x1 and y0 <= v < y1):
                return False
    return True


class Search:
    """Require the same complete arrangement on three consecutive fresh frames."""

    def __init__(self, on_match=None, colors=DEFAULT_COLORS):
        self.colors = colors
        self.target = None
        self.on_match = on_match
        self.reset_frames()

    def reset_frames(self):
        self.layout = None
        self.count = 0
        self.last_frame = None
        self.blocked = None

    def request(self, color, now):
        self.target = color
        self.reset_frames()
        # The camera pauses while the device waits for and plays the initial reply.
        self.deadline = now + 15.0
        if self.target not in self.colors:
            self.target = None
            choices = '、'.join(LABELS[color] for color in self.colors)
            return f'{choices}の中から、一色だけ言ってね。'

    def state(self, state, now):
        if state == 'listening':
            self.target = None
        if self.target:
            self.reset_frames()
            if state == 'idle':
                self.deadline = now + 5.0

    def frame(self, layout, now, *, blocked=None):
        if not self.target:
            return
        if now >= self.deadline:
            return self.timeout(now)
        self.deadline = min(self.deadline, now + 5.0)
        self.blocked = blocked
        if blocked:
            self.count = 0
            self.last_frame = now
            return
        if layout != self.layout or now - self.last_frame > 0.8:
            self.count = 0
        self.layout = layout
        self.last_frame = now
        if len(layout) != len(POSITIONS) or any(layout.count(color) != 1 for color in self.colors):
            return
        self.count += 1
        if self.count == 3:
            color = self.target
            slot = layout.index(color)
            self.target = None
            if self.on_match:
                return self.on_match(color, slot)
            return f'{LABELS[color]}は{POSITIONS[slot]}にあるよ。'

    def timeout(self, now):
        if self.target and now >= self.deadline:
            self.target = None
            if self.last_frame is None:
                return 'カメラの画像が届かなかったよ。'
            if self.blocked:
                return self.blocked
            return '色を見分けられなかったよ。置き場所を確認してね。'


class ColorPosition(Node):
    def __init__(self):
        super().__init__('color_position')
        self.scene = Scene.from_node(self)
        self.boxes = regions(self.declare_parameter('regions', DEFAULT_REGIONS).value)
        self.get_logger().info(f'Tabletop setup: {self.scene}')
        fraction = self.declare_parameter('min_fraction', 0.04).value
        if not 0 < fraction <= 1:
            raise ValueError('min_fraction must be in (0, 1]')
        self.min_fraction = fraction * self.scene.area_scale()
        self.require_full_view = False
        self.busy = False
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.search = Search(colors=self.scene.colors)
        self.hsv = {color: {} for color in DEFAULT_HSV}
        self.add_on_set_parameters_callback(self.validate_hsv)
        self.add_post_set_parameters_callback(self.apply_hsv)
        for color, channels in DEFAULT_HSV.items():
            for channel, bounds in channels.items():
                self.declare_parameter(f'hsv.{color}.{channel}', list(bounds))
        self.say = self.create_publisher(String, 'stackchan/talk/say', 10)
        self.view = self.create_publisher(CompressedImage, 'color_position/preview/compressed', 1)
        self.create_subscription(String, 'stackchan/talk/heard', self.on_heard, 10)
        self.create_subscription(String, 'stackchan/talk/state', self.on_state, 10)
        self.create_subscription(CompressedImage, 'stackchan/camera/image/compressed',
                                 self.on_image, 1)
        self.create_timer(0.1, self.poll)

    def validate_hsv(self, params):
        for param in params:
            if not param.name.startswith('hsv.'):
                continue
            if self.busy or self.pending is not None or self.search.target:
                return SetParametersResult(successful=False, reason='Adjust HSV while idle')
            hue = param.name.endswith('.h')
            limit = 179 if hue else 255
            bounds = param.value
            if (param.type_ != Parameter.Type.INTEGER_ARRAY or len(bounds) != 2
                    or not all(0 <= n <= limit for n in bounds)
                    or (not hue and bounds[0] > bounds[1])):
                return SetParametersResult(
                    successful=False, reason=f'{param.name} expects [min, max] in 0..{limit}')
        return SetParametersResult(successful=True)

    def apply_hsv(self, params):
        for param in params:
            if param.name.startswith('hsv.'):
                _, color, channel = param.name.split('.')
                self.hsv[color][channel] = tuple(param.value)

    def answer(self, text):
        if text:
            self.get_logger().info(text)
            self.say.publish(String(data=text))

    def discard_request(self):
        self.search.target = None
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None

    def on_heard(self, msg):
        self.discard_request()
        if local_stop(msg.data):
            self.on_intent('stop', None)
        elif msg.data.strip():
            self.received_while_busy = self.busy
            self.intent_deadline = monotonic() + 6
            self.pending = self.worker.submit(classify, msg.data, self.search.colors)

    def poll(self):
        now = monotonic()
        self.answer(self.search.timeout(now))
        if self.pending is None:
            return
        if now >= self.intent_deadline:
            self.discard_request()
            self.answer('指示の確認が間に合わなかったよ。')
        elif self.pending.done():
            future, self.pending = self.pending, None
            try:
                action, color = future.result()
            except Exception as exc:
                self.get_logger().warn(f'Intent classification failed: {type(exc).__name__}')
                self.answer('指示を確認できなかったよ。')
                return
            if action == 'stop' or not (self.received_while_busy or self.busy):
                self.on_intent(action, color)

    def on_intent(self, action, color):
        if action == 'stop':
            self.answer('指示を取り消したよ。')
        elif action in ('locate', 'pick'):
            self.answer(self.search.request(color, monotonic()))
        else:
            self.answer('指示がわからなかったよ。')

    def on_state(self, msg):
        if msg.data == 'listening':
            self.discard_request()
        self.search.state(msg.data, monotonic())

    def on_image(self, msg):
        if not self.search.target and not self.view.get_subscription_count():
            return
        try:
            data = np.frombuffer(msg.data, dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        except cv2.error:
            image = None
        if image is None:
            self.search.count = 0
            self.get_logger().warn('Cannot decode camera JPEG', throttle_duration_sec=5.0)
            return
        boxes = pixel_boxes(image, self.boxes)
        objects = locate(image, boxes, self.min_fraction, self.search.colors, self.hsv)
        layout = tuple(obj[0] if obj else None for obj in objects)
        # A side label is useful for speech even if the camera cropped the
        # cube. A real pick still needs three unobstructed observations.
        blocked = None
        if self.require_full_view and not aligned(objects, image, self.pick_windows):
            blocked = 'キューブがつかめる位置からずれているよ。置き場所を確認してね。'
            for obj in objects:
                if obj and obj[3]:
                    blocked = f'{LABELS[obj[0]]}が画面の端にかかっているよ。全体が見えるようにしてね。'
                    break
        self.answer(self.search.frame(layout, monotonic(), blocked=blocked))
        if self.view.get_subscription_count():
            ok, jpg = cv2.imencode('.jpg', preview(image, boxes, layout, objects))
            if ok:
                self.view.publish(CompressedImage(header=msg.header, format='jpeg',
                                                  data=jpg.tobytes()))


def main(args=None, node_type=ColorPosition):
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
