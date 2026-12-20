import pytest

from stackchan_turtlebot3.motion_voice import Announcer, phrase


@pytest.mark.parametrize('linear, angular, expected', [
    (0.1, 0.0, '前に進むよ'),
    (-0.1, 0.0, 'バックするよ'),
    (0.0, -0.4, '右に回るよ'),
    (0.0, 0.4, '左に回るよ'),
    (0.01, -0.1, None),
    (-0.1, 0.4, 'バックするよ'),
])
def test_phrase(linear, angular, expected):
    assert phrase(linear, angular) == expected


def test_debounce_stop_and_resume():
    a = Announcer()
    assert a.update(0.2, 0, 0, True) is None
    assert a.update(0.2, 0, 0.2, True) == '前に進むよ'
    a.state('idle', 0.3)
    assert a.update(0, 0, 0.4, True) is None
    assert a.update(0.2, 0, 0.45, True) is None
    assert a.update(0.2, 0, 0.7, True) is None
    assert a.update(0, 0, 0.8, True) is None
    assert a.update(0, 0, 1.0, True) is None
    assert a.update(0.2, 0, 1.1, True) is None
    assert a.update(0.2, 0, 1.3, True) == '前に進むよ'


def test_only_latest_direction_after_speech():
    a = Announcer()
    a.state('speaking', 0)
    a.update(0, -1, 0, True)
    assert a.update(0, -1, 0.2, True) is None
    a.update(0, 1, 0.3, True)
    a.state('idle', 0.4)
    assert a.update(0, 1, 0.5, True) == '左に回るよ'


def test_wait_for_listener_and_reset_after_gap():
    a = Announcer()
    a.update(-0.2, 0, 0, False)
    assert a.update(-0.2, 0, 0.2, False) is None
    assert a.update(-0.2, 0, 0.3, True) == 'バックするよ'
    assert a.update(-0.2, 0, 4, True) is None
    assert a.update(-0.2, 0, 4.2, True) == 'バックするよ'


def test_smile_follows_playback():
    from unittest.mock import Mock
    from std_msgs.msg import String
    from stackchan_turtlebot3.motion_voice import MotionVoice

    node = Mock()
    node.smile_until = None
    node.reset_smile.side_effect = lambda: MotionVoice.reset_smile(node)
    for state in ('idle', 'receiving', 'speaking', 'idle', 'idle'):
        MotionVoice.on_state(node, String(data=state))
    assert [c.args[0].data for c in node.face.publish.call_args_list] == ['happy', 'neutral']


def test_smile_timeout():
    from unittest.mock import Mock
    from stackchan_turtlebot3.motion_voice import MotionVoice

    node = Mock(smile_until=0.0)
    MotionVoice.check_smile(node)
    node.reset_smile.assert_called_once()
