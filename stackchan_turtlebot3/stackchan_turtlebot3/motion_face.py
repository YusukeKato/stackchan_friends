"""Run the odometry bridge for TurtleBot3."""

from stackchan_robot_bridge.motion_face import main as run_bridge


def main(args=None):
    run_bridge(args, node_name='turtlebot3_motion_face')
