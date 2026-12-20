from unittest.mock import patch

from stackchan_turtlebot3.motion_face import main


def test_remapping_arguments():
    args = ['--ros-args', '-r', 'odom:=/tb3/odom']
    with patch('stackchan_turtlebot3.motion_face.run_bridge') as run:
        main(args)
    run.assert_called_once_with(args, node_name='turtlebot3_motion_face')
