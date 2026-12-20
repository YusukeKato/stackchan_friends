# StackChan Friends

StackChan Friends is a collection of ROS 2 examples that show how StackChan can work with other robots.

## Supported robots

| Robot (product page) | Support | Software |
| --- | --- | --- |
| [StackChan](https://shop.m5stack.com/products/stackchan-kawaii-co-created-open-source-ai-desktop-robot) | Required for all examples | [Firmware](https://github.com/YusukeKato/stack-chan_micro-ros_arduino) |
| [TurtleBot3](https://docs.robotis.com/docs/systems/turtlebot3/overview/) | Motion Face | [ROS 2](https://github.com/ROBOTIS-GIT/turtlebot3) |
| [Raspberry Pi Mouse](https://rt-net.jp/mobility/products/raspberry-pi-mouse) | Motion Face | [ROS 2](https://github.com/YusukeKato/raspimouse_python_ros2) · [Driver](https://github.com/YusukeKato/raspimouse_python_driver) |
| [RasPiGibbon](https://rt-net.jp/humanoid/raspberry-pi-gibbon) | Planned | [ROS 2](https://github.com/YusukeKato/raspigibbon_python_ros2) · [Driver](https://github.com/YusukeKato/raspigibbon_python_driver) |

## System overview

The main PC runs the ROS 2 apps. Each robot controls its own hardware.

```mermaid
flowchart TB
    mouse["Raspberry Pi Mouse<br/>Wheel motors and sensors"]
    tb3["TurtleBot3<br/>Mobile base and LiDAR"]
    arm["RasPiGibbon<br/>Arm controller"]
    subgraph pc["Main PC · ROS 2"]
        app["stackchan_friends<br/>ROS 2 examples"]
        agent["micro-ROS Agent"]
        app -->|Commands| agent
    end
    face["StackChan<br/>Display and sensors"]
    mouse -->|Robot data| app
    tb3 -->|Robot data| app
    arm -. Planned .-> app
    agent -->|micro-ROS| face
```

## Build

Use Ubuntu 24.04 and ROS 2 Jazzy. Run these commands in the repository root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Motion Face example

Run `motion_face` to make StackChan smile when your robot moves.
Its face returns to normal when the robot stops or sends no odometry data for about one second.

Start your robot and connect StackChan via micro-ROS.
Use the same `ROS_DOMAIN_ID` on all devices. Run one command for your robot.

| Robot | Command |
| --- | --- |
| TurtleBot3 | `ros2 run stackchan_turtlebot3 motion_face` |
| Raspberry Pi Mouse | `ros2 run stackchan_raspimouse motion_face` |

The node reads `/odom` and sends expressions to `/stackchan/face/expression`.
If your robot uses `/tb3/odom`, add `--ros-args -r odom:=/tb3/odom` to the command.

## License

[Apache 2.0](LICENSE)
