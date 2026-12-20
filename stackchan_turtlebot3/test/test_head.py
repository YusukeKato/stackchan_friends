import math

import pytest

from stackchan_turtlebot3.head import HeadYaw


@pytest.mark.parametrize('v, w, degrees', [
    (0.03, 0, -15),
    (-0.03, 0, 15),
    (0, -math.pi / 20, 45),
    (0, math.pi / 20, -45),
    (0.03, -0.2, -15),
    (0, -1, 60),
])
def test_five_seconds(v, w, degrees):
    head = HeadYaw(100)
    yaw = 0.0
    for i in range(101):
        now = i / 20
        head.feedback(yaw, now)
        target = head.update(v, w, now)
        if target is not None:
            assert abs(target - yaw) <= math.radians(1.51)
            yaw = target
    assert math.degrees(yaw) == pytest.approx(degrees, abs=0.51)
    assert head.update(0, 0, 5.05) is None


def test_feedback_required_and_gaps_do_not_move_head():
    head = HeadYaw(100)
    assert head.update(0.1, 0, 0) is None
    assert head.update(0.1, 0, 0.1) is None
    head.feedback(0.3, 0.1)
    assert head.update(0.1, 0, 0.2) == pytest.approx(0.3 - math.radians(1))
    head.feedback(0.5, 1.0)
    assert head.update(0.1, 0, 1.0) is None
    assert head.update(0.1, 0, 1.1) == pytest.approx(0.5 - math.radians(1))
    for i in range(12, 16):
        head.update(0.1, 0, i / 10)
    assert head.update(0.1, 0, 1.6) is None
    head.feedback(1.5, 1.6)
    assert head.update(0.1, 0, 1.7) is None
