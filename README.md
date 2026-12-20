# StackChan Friends

StackChan Friends is a collection of ROS 2 examples that show how StackChan can work with other robots.

## Supported robots

| Robot (product page) | Support | Software |
| --- | --- | --- |
| [StackChan](https://shop.m5stack.com/products/stackchan-kawaii-co-created-open-source-ai-desktop-robot) | Required for all examples | [Firmware](https://github.com/YusukeKato/stack-chan_micro-ros_arduino) |
| [TurtleBot3](https://docs.robotis.com/docs/systems/turtlebot3/overview/) | Motion Voice, Motion Face | [ROS 2](https://github.com/ROBOTIS-GIT/turtlebot3) |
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

## Motion Voice example (TurtleBot3)

StackChan speaks once when TurtleBot3 starts moving or changes direction.
It smiles while speaking and returns to a neutral face when playback ends.
Run this example separately from Motion Face.
The PC reads `/odom` and sends text to `/stackchan/talk/say`.
This example sends no motor commands and needs no OpenAI API key.

| Motion | Speech | Head turns |
| --- | --- | --- |
| Forward | 前に進むよ | Right |
| Backward | バックするよ | Left |
| Turn right in place | 右に回るよ | Left |
| Turn left in place | 左に回るよ | Right |

StackChan turns its head slowly and holds the angle when the robot stops.
Left and right are from StackChan's point of view. The head turns about
15° per 15 cm of travel and counters turns up to 60° from center.
This uses odometry only. To reduce the effect on straight paths, add
`--ros-args -p yaw_deg_per_meter:=50.0` (default 100.0).

On curves, StackChan announces forward or backward motion.
It skips short changes during speech and stays silent when stopped.
Speech may start after a short move ends.

Start TurtleBot3 and use the same `ROS_DOMAIN_ID` on the PC.
Use [StackChan's Talk setup](https://github.com/YusukeKato/stack-chan_micro-ros_arduino#talk) with `ENABLE_TALK = true`.
If the agent, VOICEVOX and talk node are already running, skip terminal 1.

```bash
# Terminal 1, in the StackChan ROS 2 workspace
source install/setup.bash
env -u OPENAI_API_KEY ros2 launch stackchan_ros2 talk.launch.py agent:=true voicevox:=true no_body:=true

# Terminal 2, in this repository
source install/setup.bash
ros2 run stackchan_turtlebot3 motion_voice
```

Wait for VOICEVOX and StackChan to connect before driving.
For a different topic, add `--ros-args -r odom:=/tb3/odom`.

VOICEVOX:春日部つむぎ (default voice)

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
