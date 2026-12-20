# StackChan Friends

StackChan smiles when your robot moves. Its face returns to normal when the robot stops or when no odometry data arrives for about one second.

## System overview

The main PC runs the ROS 2 apps. Each robot controls its own hardware.

```mermaid
flowchart TB
    mouse["Raspberry Pi Mouse<br/>Wheel motors and sensors"]
    tb3["TurtleBot3<br/>Mobile base and LiDAR"]
    arm["RasPiGibbon<br/>Arm controller"]
    subgraph pc["Main PC · ROS 2"]
        app["stackchan_friends<br/>Choose an expression"]
        agent["micro-ROS Agent"]
        app -->|Expression| agent
    end
    face["StackChan<br/>Display and sensors"]
    mouse -->|/odom| app
    tb3 -->|/odom| app
    arm -. Planned .-> app
    agent -->|micro-ROS| face
```

See the robot software for Raspberry Pi Mouse ([ROS 2](https://github.com/YusukeKato/raspimouse_python_ros2), [driver](https://github.com/YusukeKato/raspimouse_python_driver)) and RasPiGibbon ([ROS 2](https://github.com/YusukeKato/raspigibbon_python_ros2), [driver](https://github.com/YusukeKato/raspigibbon_python_driver)).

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
