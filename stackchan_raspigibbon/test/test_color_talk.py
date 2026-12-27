from concurrent.futures import Future
import json
from unittest.mock import Mock, patch

import cv2
import numpy as np
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import CompressedImage
from stackchan_ros2 import talk
from std_msgs.msg import String

from stackchan_raspigibbon import color_talk
from stackchan_raspigibbon.color_pick_and_place import ColorPickAndPlace, PickAndPlace
from stackchan_raspigibbon.scene import DEFAULT_COLORS


def response(action, color, **extra):
    content = json.dumps(dict(action=action, color=color, **extra))
    return {'choices': [{'finish_reason': 'stop', 'message': {'content': content}}]}


def test_speech_adapter():
    node = Mock(api_key='test', args=Mock(save_dir='', stt_model='mock'))
    node.reply_to.side_effect = lambda text: color_talk.ColorTalk.reply_to(node, text)
    with patch.object(talk, 'wav_info', return_value=(1, 0.5)), \
            patch.object(talk, 'normalize', return_value=b'audio'), \
            patch.object(talk, 'transcribe', return_value='青色はどこ？') as stt, \
            patch.object(talk, 'chat') as chat:
        talk.TalkNode.talk(node, b'audio')
        stt.assert_called_once_with('test', 'mock', b'audio')
        chat.assert_not_called()
    node.heard_pub.publish.assert_called_once_with(String(data='青色はどこ？'))
    node.say.assert_called_once_with('確認するね。')
    color_talk.ColorTalk.reply_to(node, '止めて。')
    node.say.assert_called_once()
    color_talk.ColorTalk.on_text(node, String(data='赤'))
    node.heard_pub.publish.assert_called_with(String(data='赤'))


@pytest.fixture
def api(monkeypatch):
    monkeypatch.setenv('OPENAI_API_KEY', 'fake')
    with patch.object(color_talk, 'openai_request') as request:
        yield request


def test_structured_output_contract(api):
    api.return_value = response('stop', None)
    assert color_talk.classify('発話', ('green',)) == ('stop', None)
    path, key, data, mime = api.call_args.args
    assert (path, key, mime) == ('/chat/completions', 'fake', 'application/json')
    body = json.loads(data)
    assert body['messages'][-1] == {'role': 'user', 'content': '発話'}
    schema = body['response_format']['json_schema']
    assert schema['strict'] and not schema['schema']['additionalProperties']
    assert schema['schema']['properties']['color']['enum'] == ['green', None]


@pytest.mark.parametrize('reply', [
    response('pick', 'green'), response('pick', None), response('stop', 'blue'),
    response('pick', 'blue', position='right'), response('move', 'red'),
    {'choices': [{'finish_reason': 'length', 'message': {}}]},
    {'choices': [{'finish_reason': 'stop', 'message': {'refusal': 'refused'}}]},
    {'choices': [{'finish_reason': 'stop', 'message': {'content': 'invalid'}}]},
])
def test_reject_invalid_response(api, reply):
    api.return_value = reply
    with pytest.raises(ValueError):
        color_talk.classify('発話', DEFAULT_COLORS)


@pytest.fixture
def node(monkeypatch, api):
    # Exercise real node initialization and parameters without a live action client.
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(args=['--ros-args', '-p', 'hardware:=true', '-p', 'cube_size_mm:=25.0',
                     '-p', 'pick_windows:=[0.18,0.4,0.32,0.6,0.68,0.4,0.82,0.6]'])
    try:
        with patch('stackchan_raspigibbon.color_pick_and_place.ActionClient'):
            n = ColorPickAndPlace()
            n.answer = Mock()
            try:
                yield n
            finally:
                n.worker.shutdown()
                n.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('action,color,expected', [
    ('locate', 'blue', None), ('none', None, None),
    ('pick', 'red', PickAndPlace.Goal.RIGHT), ('pick', 'blue', PickAndPlace.Goal.LEFT),
])
def test_intent_to_camera_to_goal(api, node, action, color, expected):
    api.return_value = response(action, color)
    image = np.zeros((120, 160, 3), np.uint8)
    image[48:72, 28:52] = (255, 0, 0)
    image[48:72, 108:132] = (0, 0, 255)
    frame = CompressedImage(data=cv2.imencode('.jpg', image)[1].tobytes())
    node.on_heard(String(data='発話'))
    node.pending.result(timeout=2)
    node.poll()
    node.on_state(String(data='speaking'))
    for _ in range(3):
        node.on_image(frame)
    node.client.send_goal_async.assert_not_called()
    node.on_state(String(data='idle'))
    node.on_image(frame)
    node.on_image(frame)
    node.client.send_goal_async.assert_not_called()
    node.on_image(frame)
    if expected is None:
        node.client.send_goal_async.assert_not_called()
        if action == 'locate':
            node.answer.assert_called_with('青は左にあるよ。')
    else:
        node.client.send_goal_async.assert_called_once()
        goal = node.client.send_goal_async.call_args.args[0]
        assert goal == PickAndPlace.Goal(pick_position=expected, hardware=True, cube_size_mm=25.)


@pytest.fixture
def submitted(node):
    goal = Future()
    node.client.send_goal_async.return_value = goal
    node.pick = True
    node.match('red', 0)
    assert node.busy
    node.answer.reset_mock()
    return goal


@pytest.mark.parametrize('status,success,reply', [
    (GoalStatus.STATUS_SUCCEEDED, True, '終わった'),
    (GoalStatus.STATUS_SUCCEEDED, False, '完了できなかった'),
    (GoalStatus.STATUS_CANCELED, False, '中止'),
    (GoalStatus.STATUS_ABORTED, False, '完了できなかった'),
])
def test_result_waits_for_idle_and_speaks_once(node, submitted, status, success, reply):
    result = Future()
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = result
    submitted.set_result(handle)
    node.on_state(String(data='speaking'))
    result.set_result(Mock(status=status, result=PickAndPlace.Result(success=success)))
    node.check_action()
    assert node.busy and node.goal_handle is None
    node.answer.assert_not_called()
    node.on_state(String(data='idle'))
    node.check_action()
    node.check_action()
    assert not node.busy and reply in node.answer.call_args.args[0]
    node.answer.assert_called_once()
    node.client.send_goal_async.assert_called_once()


def test_rejected_goal_clears_busy(node, submitted):
    submitted.set_result(Mock(accepted=False))
    assert not node.busy and node.goal_handle is None
    assert '受け付けなかった' in node.answer.call_args.args[0]


@pytest.mark.parametrize('when', ['before_accept', 'moving', 'timeout'])
def test_stop_or_timeout_cancels_once_without_retry(node, submitted, when):
    handle = Mock(accepted=True)
    if when == 'before_accept':
        node.on_heard(String(data='止めて。'))
    submitted.set_result(handle)
    if when == 'moving':
        node.on_heard(String(data='止めて。'))
    elif when == 'timeout':
        node.deadline = 0
    node.check_action()
    node.check_action()
    assert node.busy and node.deadline is None
    handle.cancel_goal_async.assert_called_once()
    node.client.send_goal_async.assert_called_once()


@pytest.fixture
def pending_worker(node):
    with patch.object(node.worker, 'submit', side_effect=lambda *args: Future()) as submit:
        yield submit


def test_local_stop_discards_inflight_intent(node, pending_worker):
    node.on_heard(String(data='赤を取って'))
    stale = node.pending
    stale.set_running_or_notify_cancel()
    node.on_heard(String(data='止めて。'))
    stale.set_result(('pick', 'red'))
    node.poll()
    assert pending_worker.call_count == 1
    assert node.pending is node.search.target is None


def test_no_delayed_pick_after_busy_listening_or_failure(node, pending_worker):
    node.busy = True
    node.on_heard(String(data='赤を取って'))
    node.busy = False
    node.pending.set_result(('pick', 'red'))
    node.poll()
    assert node.search.target is None
    node.on_heard(String(data='赤を取って'))
    node.on_state(String(data='listening'))
    assert node.pending is None
    node.on_heard(String(data='赤を取って'))
    node.pending.set_exception(TimeoutError())
    node.poll()
    assert node.search.target is None
    node.on_heard(String(data='赤を取って'))
    node.pending.set_result(('pick', 'red'))
    node.intent_deadline = 0
    node.poll()
    assert node.search.target is None
    node.client.send_goal_async.assert_not_called()
