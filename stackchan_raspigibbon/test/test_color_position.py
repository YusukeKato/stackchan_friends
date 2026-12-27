from itertools import permutations
from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import rclpy
import yaml
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from stackchan_raspigibbon.color_detector import (
    COLORS, DEFAULT_HSV, DEFAULT_REGIONS, LABELS, POSITIONS, detect, pixel_boxes,
    locate, regions,
)
from stackchan_raspigibbon.color_position import ColorPosition, Search, aligned
from stackchan_raspigibbon.scene import DEFAULT_COLORS, Scene


BGR = {'red': (0, 0, 240), 'blue': (240, 0, 0), 'green': (0, 180, 0)}


def jpeg(order):
    image = np.full((120, 160, 3), 150, np.uint8)
    for x, color in zip((40, 120), order):
        image[48:72, x-12:x+12] = BGR[color]
    ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 15])
    assert ok
    return CompressedImage(format='jpeg', data=data.tobytes())


@pytest.mark.parametrize('order', list(permutations(COLORS, 2)))
def test_compressed_camera_to_spoken_position(order):
    node = Mock(boxes=regions(DEFAULT_REGIONS), hsv=DEFAULT_HSV, min_fraction=0.04, require_full_view=False,
                search=Search(colors=order))
    node.answer.side_effect = lambda text: ColorPosition.answer(node, text)
    node.view.get_subscription_count.return_value = 1
    frame = jpeg(order)
    for color in order:
        node.say.reset_mock()
        ColorPosition.on_intent(node, 'locate', color)
        for state in ('receiving', 'speaking', 'idle'):
            ColorPosition.on_state(node, String(data=state))
        for _ in range(2):
            ColorPosition.on_image(node, frame)
        node.say.publish.assert_not_called()
        for _ in range(3):
            ColorPosition.on_image(node, frame)
        expected = f'{LABELS[color]}は{POSITIONS[order.index(color)]}にあるよ。'
        node.say.publish.assert_called_once_with(String(data=expected))
    preview = node.view.publish.call_args.args[0]
    assert cv2.imdecode(np.frombuffer(preview.data, np.uint8), 1).shape == (360, 480, 3)


def test_color_thresholds():
    def classify(hsv, fraction):
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        frame = cv2.copyMakeBorder(bgr, 1, 1, 1, 1, cv2.BORDER_CONSTANT)
        return detect(frame, [(1, 1, 21, 21)], fraction)[0]

    hsv = np.full((20, 20, 3), (178, 230, 200), np.uint8)
    assert classify(hsv, 0.04) == 'red'
    hsv[:10] = (110, 255, 255)
    assert classify(hsv, 0.04) is None
    hsv[:] = (50, 30, 230)
    assert classify(hsv, 0.04) is None
    hsv[:2, :6] = (50, 255, 230)
    assert classify(hsv, 0.04) is None


def test_scene_yaml_and_live_hsv(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'config' / 'scene.yaml'
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(args=['--ros-args', '--params-file', str(path)])
    node = None
    try:
        node = ColorPosition()
        assert node.scene == Scene(tuple(params['colors']), params['cube_size_mm'], params['distance_mm'])
        assert node.min_fraction == pytest.approx(params['min_fraction'] * node.scene.area_scale())
        for color, channels in params['hsv'].items():
            assert node.hsv[color] == {k: tuple(v) for k, v in channels.items()}
        msg = Parameter('hsv.blue.v', value=[40, 255]).to_parameter_msg()
        update = Parameter.from_parameter_msg(msg)
        assert node.set_parameters([update])[0].successful
        assert node.hsv['blue']['v'] == (40, 255)
        for attr in ('pending', 'busy'):
            setattr(node, attr, True)
            assert not node.set_parameters([update])[0].successful
            setattr(node, attr, None if attr == 'pending' else False)
        node.search.request(node.scene.colors[0], 0)
        assert not node.set_parameters([update])[0].successful
    finally:
        if node is not None:
            node.worker.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


def test_custom_hsv_is_inclusive_and_isolated_by_color():
    # Use the round-tripped HSV values to avoid color conversion rounding.
    image = np.full((20, 20, 3), (50, 20, 10), np.uint8)
    h, s, v = map(int, cv2.cvtColor(image, cv2.COLOR_BGR2HSV)[0, 0])
    boxes = [(0, 0, 20, 20)]
    assert detect(image, boxes, 0.04) == (None,)
    bounds = {'h': (h, h), 's': (s, s), 'v': (v, v)}
    assert detect(image, boxes, 0.04, hsv=dict(DEFAULT_HSV, blue=bounds)) == ('blue',)
    for channel, value, limit in [('h', h, 179), ('s', s, 255), ('v', v, 255)]:
        for outside in [(0, value - 1), (value + 1, limit)]:
            custom = dict(DEFAULT_HSV, blue={**bounds, channel: outside})
            assert detect(image, boxes, 0.04, hsv=custom) == (None,)


@pytest.mark.parametrize('channel,values', [
    ('h', [180, 0]), ('s', [-1, 255]), ('v', [60, 256]),
    ('s', [200, 20]), ('v', [50]), ('h', [0., 1.]),
])
def test_invalid_hsv(channel, values):
    node = Mock(busy=False, pending=None, search=Search())
    param = Parameter(f'hsv.red.{channel}', value=values)
    assert not ColorPosition.validate_hsv(node, [param]).successful


def test_custom_regions():
    boxes = regions([0.05, 0.05, 0.25, 0.25, 0.6, 0.6, 0.8, 0.8])
    image = np.zeros((100, 100, 3), np.uint8)
    for start, color in zip((5, 60), DEFAULT_COLORS):
        image[start:start+20, start:start+20] = BGR[color]
    assert detect(image, pixel_boxes(image, boxes), 0.9) == DEFAULT_COLORS
    with pytest.raises(ValueError):
        regions([0, 0, 0.5, 1] * 3)
    with pytest.raises(ValueError):
        regions([0, 0, 0.6, 1, 0.5, 0, 1, 1])


def test_fresh_frames_after_speech_and_layout_change():
    search = Search()
    search.request('red', 0)
    for t in (0.1, 0.2):
        assert search.frame(DEFAULT_COLORS, t) is None
    search.state('speaking', 0.3)
    search.state('idle', 2)
    for t in (2.1, 2.2):
        assert search.frame(DEFAULT_COLORS, t) is None
    for t in (2.3, 2.4, 3.4, 3.6):
        assert search.frame(DEFAULT_COLORS[::-1], t) is None
    assert search.frame(DEFAULT_COLORS[::-1], 3.8) == '赤は右にあるよ。'


@pytest.mark.parametrize('layout', [('red', 'red'), ('red', None), ('red', None, 'blue')])
def test_ambiguous_layout(layout):
    search = Search()
    search.request('red', 0)
    for t in (0.2, 0.4, 0.6, 0.8):
        assert search.frame(layout, t) is None
    assert '見分けられなかった' in search.timeout(6)
    assert search.timeout(7) is None


def test_late_third_frame_cannot_trigger_pick():
    callback = Mock()
    search = Search(callback)
    search.request('red', 0)
    search.state('idle', 0)
    search.frame(DEFAULT_COLORS, 4.7)
    search.frame(DEFAULT_COLORS, 4.9)
    assert search.frame(DEFAULT_COLORS, 5.0)
    callback.assert_not_called()


def test_single_color_accepts_empty_side_and_rejects_duplicate():
    search = Search(colors=('green',))
    search.request('green', 0)
    for t in (0.1, 0.2, 0.3):
        assert search.frame(('green', 'green'), t) is None
    for t in (0.4, 0.5):
        assert search.frame((None, 'green'), t) is None
    assert search.frame((None, 'green'), 0.6) == '緑は右にあるよ。'


def test_missing_frames_invalid_request_and_cancel():
    search = Search()
    search.request('blue', 0)
    search.state('idle', 6)
    assert search.timeout(10) is None
    assert 'カメラ' in search.timeout(11)
    assert '一色' in search.request('unknown', 12)
    search.request('red', 13)
    search.state('listening', 14)
    assert search.timeout(30) is None


def test_invalid_jpeg_breaks_streak():
    node = Mock(boxes=regions(DEFAULT_REGIONS), hsv=DEFAULT_HSV, min_fraction=0.04, require_full_view=False,
                search=Search())
    node.answer.side_effect = lambda text: ColorPosition.answer(node, text)
    node.view.get_subscription_count.return_value = 0
    ColorPosition.on_intent(node, 'locate', 'blue')
    valid = jpeg(DEFAULT_COLORS)
    for frame in [valid, valid, CompressedImage(data=b'broken'), valid, valid]:
        ColorPosition.on_image(node, frame)
    node.say.publish.assert_not_called()
    ColorPosition.on_image(node, valid)
    node.say.publish.assert_called_once_with(String(data='青は右にあるよ。'))


def test_crossing_center_counts_once():
    image = np.zeros((120, 160, 3), np.uint8)
    image[45:75, 55:85] = BGR['red']
    boxes = pixel_boxes(image, regions(DEFAULT_REGIONS))
    assert detect(image, boxes, 0.04) == ('red', None)


def test_green_disabled_and_missing_blue():
    callback = Mock()
    search = Search(callback)
    assert '赤、青' in search.request('green', 0)
    for t in (0.1, 0.2, 0.3):
        assert search.frame(('red', 'blue'), t) is None
    search.request('red', 1)
    for t in (1.1, 1.2, 1.3):
        assert search.frame((None, 'red'), t) is None
    callback.assert_not_called()


@pytest.mark.parametrize('color', DEFAULT_COLORS)
def test_cropped_cube_blocks_physical_pick(color):
    image = np.full((120, 160, 3), 150, np.uint8)
    image[45:82, :44] = BGR['red']
    image[45:79, 114:153] = BGR['blue']
    msg = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', image)[1].tobytes())
    callback = Mock()
    node = Mock(boxes=regions(DEFAULT_REGIONS), hsv=DEFAULT_HSV, min_fraction=0.04,
                require_full_view=True, pick_windows=regions(DEFAULT_REGIONS), search=Search(callback))
    node.view.get_subscription_count.return_value = 0
    ColorPosition.on_intent(node, 'pick', color)
    for _ in range(3):
        ColorPosition.on_image(node, msg)
    callback.assert_not_called()
    assert '赤が画面の端' in node.search.timeout(node.search.deadline)
    node.require_full_view = False
    ColorPosition.on_intent(node, 'locate', 'red')
    for _ in range(3):
        ColorPosition.on_image(node, msg)
    callback.assert_called_once_with('red', 0)


def test_blocked_frame_resets_pick_streak_and_reason():
    callback = Mock()
    search = Search(callback)
    search.request('blue', 0)
    layout = ('blue', 'red')
    for t in (0.2, 0.4):
        search.frame(layout, t)
    search.frame(layout, 0.6, blocked='赤が画面の右端')
    for t in (0.8, 1.0):
        search.frame(layout, t)
    callback.assert_not_called()
    search.frame(layout, 1.2)
    callback.assert_called_once_with('blue', 0)
    search.request('red', 2)
    assert 'カメラ' in search.timeout(search.deadline)


def test_two_cubes_in_one_half_are_ambiguous():
    image = np.full((120, 160, 3), 150, np.uint8)
    image[45:75, 5:35] = BGR['red']
    image[45:75, 44:74] = BGR['blue']
    assert detect(image, pixel_boxes(image, regions(DEFAULT_REGIONS)), 0.04) == (None, None)


@pytest.mark.parametrize('color', DEFAULT_COLORS)
def test_only_visible_color_contributes_to_area_and_center(color):
    image = np.full((120, 160, 3), 175, np.uint8)
    boxes = pixel_boxes(image, regions(DEFAULT_REGIONS))
    image[45:75, 30:50] = 0
    image[45:60, 30:50] = BGR[color]
    assert detect(image, boxes, 0.04) == (None, None)
    image[60:65, 30:50] = BGR[color]
    assert locate(image, boxes, 0.04)[0] == (color, 39.5, 54.5, False)


def test_pick_windows_reject_misalignment():
    windows = regions([0.18, 0.4, 0.32, 0.6, 0.68, 0.4, 0.82, 0.6])
    order = DEFAULT_COLORS
    image = cv2.imdecode(np.frombuffer(jpeg(order).data, np.uint8), cv2.IMREAD_COLOR)
    objects = locate(image, pixel_boxes(image, regions(DEFAULT_REGIONS)), 0.04, order)
    assert tuple(obj[0] for obj in objects) == order
    assert aligned(objects, image, windows)
    left, right = objects
    assert not aligned([(left[0], 72., 60., False), right], image, windows)
    assert not aligned([left, (right[0], 120., 90., False)], image, windows)


@pytest.mark.parametrize('kwargs', [
    {'colors': ()}, {'colors': ('red', 'red')}, {'colors': ('yellow',)},
    {'colors': COLORS}, {'cube_size_mm': 0.}, {'cube_size_mm': np.nan},
    {'distance_mm': np.inf}, {'distance_mm': 30.},
])
def test_invalid_scene(kwargs):
    with pytest.raises(ValueError):
        Scene(**kwargs)


def test_cube_size_and_distance_scale():
    assert Scene().area_scale() == 1
    assert Scene(distance_mm=560.).area_scale() == 0.25
    assert Scene(cube_size_mm=60.).area_scale() == 4
