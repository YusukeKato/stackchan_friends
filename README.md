# StackChan Friends

ROS 2 examples for StackChan and other robots.

## 1. Set up

- Use Ubuntu 24.04, ROS 2 Jazzy and Docker on the PC.
- [Set up StackChan](https://github.com/YusukeKato/stack-chan_micro-ros_arduino#talk) with `ENABLE_TALK = true` for voice.
- Start the robot's ROS 2 nodes. Use `ROS_DOMAIN_ID=0` on the robot and PC.

## 2. Start StackChan on the PC

In terminal 1, start the agent, VOICEVOX and the talk node if needed.

```bash
source ~/ros2_ws/install/setup.bash
env -u OPENAI_API_KEY ros2 launch stackchan_ros2 talk.launch.py agent:=true voicevox:=true no_body:=true
```

## 3. Run one example

In terminal 2, run these commands from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 run stackchan_turtlebot3 motion_voice
```

Drive TurtleBot3 with your usual controller. StackChan smiles and says the direction in Japanese (VOICEVOX:春日部つむぎ).

For a smile only, replace the last command with one of these.

| Robot | Command |
| --- | --- |
| TurtleBot3 | `ros2 run stackchan_turtlebot3 motion_face` |
| Raspberry Pi Mouse | `ros2 run stackchan_raspimouse motion_face` |

If your robot uses `/tb3/odom` instead of `/odom`, add `--ros-args -r odom:=/tb3/odom`.

## Supported robots

| Robot (product page) | Support | Software |
| --- | --- | --- |
| [StackChan](https://shop.m5stack.com/products/stackchan-kawaii-co-created-open-source-ai-desktop-robot) | Required for all examples | [Firmware](https://github.com/YusukeKato/stack-chan_micro-ros_arduino) |
| [TurtleBot3](https://docs.robotis.com/docs/systems/turtlebot3/overview/) | Motion Voice, Motion Face | [ROS 2](https://github.com/ROBOTIS-GIT/turtlebot3) |
| [Raspberry Pi Mouse](https://rt-net.jp/mobility/products/raspberry-pi-mouse) | Motion Face | [ROS 2](https://github.com/YusukeKato/raspimouse_python_ros2) · [Driver](https://github.com/YusukeKato/raspimouse_python_driver) |
| [RasPiGibbon](https://rt-net.jp/humanoid/raspberry-pi-gibbon) | Planned | [ROS 2](https://github.com/YusukeKato/raspigibbon_python_ros2) · [Driver](https://github.com/YusukeKato/raspigibbon_python_driver) |

## System overview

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

## License

[Apache 2.0](LICENSE)
