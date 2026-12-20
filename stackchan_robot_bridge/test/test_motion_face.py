import pytest

from stackchan_robot_bridge.motion_face import expression


@pytest.mark.parametrize('linear, angular, expected', [
    (0.0, 0.0, 'neutral'),
    (0.01, -0.1, 'neutral'),
    (0.2, 0.0, 'happy'),
    (-0.2, 0.0, 'happy'),
    (0.0, -0.3, 'happy'),
])
def test_expression(linear, angular, expected):
    assert expression(linear, angular) == expected
