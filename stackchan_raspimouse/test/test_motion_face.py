from stackchan_raspimouse.motion_face import expression, main


def test_original_interface():
    assert callable(main)
    assert expression(0.1, 0.0) == 'happy'
