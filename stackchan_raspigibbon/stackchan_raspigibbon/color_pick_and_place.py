"""Send a fixed-slot action only for an explicit Japanese pick request."""

from time import monotonic

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from std_msgs.msg import UInt64
from stackchan_raspigibbon_interfaces.action import PickAndPlace

from .color_detector import LABELS, POSITIONS, regions
from .color_position import ColorPosition, main as spin


class ColorPickAndPlace(ColorPosition):
    def __init__(self):
        super().__init__()
        self.hardware = self.declare_parameter('hardware', False).value
        if not self.hardware:
            raise ValueError('Use color_position for camera-only operation')
        # Keep the clearance check for the example arm poses out of camera-only mode.
        if self.scene.distance_mm <= 100.0 + self.scene.cube_size_mm / 2:
            raise ValueError('Allow room for the cube beyond the 100 mm arm reach')
        self.pick_windows = regions(self.declare_parameter(
            'pick_windows', Parameter.Type.DOUBLE_ARRAY).value)
        self.client = ActionClient(self, PickAndPlace, 'raspigibbon/pick_and_place')
        self.ack = self.create_publisher(UInt64, 'raspigibbon/pick_and_place/ack', 1)
        self.search.on_match = self.match
        self.pick = False
        self.talk_busy_until = 0
        self.pending_result = None
        self.goal_handle = None
        self.create_timer(0.5, self.check_action)

    def on_intent(self, action, color):
        self.pick = action == 'pick'
        self.require_full_view = self.pick
        if action == 'stop' and self.busy and self.pending_result is None:
            if self.deadline is not None:
                self.deadline = None
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
            self.answer('停止をリクエストしたよ。')
            return
        super().on_intent(action, color)

    def on_state(self, msg):
        super().on_state(msg)
        # Ignore frames until the initial spoken reply finishes.
        self.talk_busy_until = 0 if msg.data == 'idle' else monotonic() + 12

    def on_image(self, msg):
        if monotonic() >= self.talk_busy_until:
            super().on_image(msg)

    def match(self, color, slot):
        location = f'{LABELS[color]}は{POSITIONS[slot]}にあるよ。'
        if not self.pick:
            return location
        if not self.client.server_is_ready():
            return location + 'アームに接続できないよ。'
        self.busy = True
        self.start_by = monotonic() + 5
        self.deadline = monotonic() + 180
        position = (PickAndPlace.Goal.LEFT, PickAndPlace.Goal.RIGHT)[slot]
        goal = PickAndPlace.Goal(pick_position=position, hardware=self.hardware,
                                 cube_size_mm=self.scene.cube_size_mm)
        future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_goal)
        return location + 'つかんでみるね。'

    def on_feedback(self, msg):
        # Only the submitting client may keep its accepted, non-cancelled goal alive.
        if (not msg.feedback.heartbeat or self.goal_handle is None
                or msg.goal_id != self.goal_handle.goal_id or self.deadline is None):
            return
        now = monotonic()
        if now >= self.deadline or (self.start_by is not None and now >= self.start_by):
            return
        self.start_by = None
        self.ack.publish(UInt64(data=msg.feedback.heartbeat))

    def on_goal(self, future):
        if future.exception() or not future.result().accepted:
            self.busy = False
            self.answer('アームが指示を受け付けなかったよ。')
            return
        self.goal_handle = future.result()
        self.goal_handle.get_result_async().add_done_callback(self.on_result)
        if self.deadline is None:
            self.goal_handle.cancel_goal_async()

    def on_result(self, future):
        self.goal_handle = None
        if not future.exception():
            response = future.result()
            if response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success:
                self.pending_result = '動作が終わったよ。'
                return
            if response.status == GoalStatus.STATUS_CANCELED:
                self.pending_result = '動作を中止したよ。アームを確認してね。'
                return
            self.get_logger().warn(response.result.message)
        self.pending_result = '動作を完了できなかったよ。アームを確認してね。'

    def check_action(self):
        if self.pending_result:
            if monotonic() >= self.talk_busy_until:
                self.answer(self.pending_result)
                self.pending_result = None
                self.busy = False
            return
        if self.busy and self.deadline is not None and monotonic() >= self.deadline:
            # Stay busy until a definitive result. Never retry a physical move.
            self.deadline = None
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
            self.answer('動作の完了を確認できないよ。アームを確認してね。')


def main(args=None):
    spin(args, node_type=ColorPickAndPlace)
