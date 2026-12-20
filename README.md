# StackChan Friends

StackChan smiles when your robot moves. Its face returns to normal when the robot stops or when no odometry data arrives for about one second.

## Build

Use Ubuntu 24.04 and ROS 2 Jazzy. Run these commands in the repository root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run

Start your robot and connect [StackChan via micro-ROS](https://github.com/YusukeKato/stack-chan_micro-ros_arduino).
Use the same `ROS_DOMAIN_ID` on all devices. Run one command for your robot.

| Robot | Command |
| --- | --- |
| TurtleBot3 | `ros2 run stackchan_turtlebot3 motion_face` |
| Raspberry Pi Mouse | `ros2 run stackchan_raspimouse motion_face` |

The node reads `/odom` and sends expressions to `/stackchan/face/expression`.
If your robot uses `/tb3/odom`, add `--ros-args -r odom:=/tb3/odom` to the command.

## License

[Apache 2.0](LICENSE)
