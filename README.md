# StackChan Friends

A collection of ROS 2 packages that connect StackChan with other robots.
The examples target Ubuntu 24.04 and ROS 2 Jazzy.

## Robots and packages

[StackChan](https://shop.m5stack.com/products/stackchan-kawaii-co-created-open-source-ai-desktop-robot)
connects to the PC through [micro-ROS firmware](https://github.com/YusukeKato/stack-chan_micro-ros_arduino).
Each package README describes its examples, dependencies and setup.

| Robot | Package README | Robot software |
| --- | --- | --- |
| [TurtleBot3](https://docs.robotis.com/docs/systems/turtlebot3/overview/) | [stackchan_turtlebot3](stackchan_turtlebot3/README.md) | [ROS 2](https://github.com/ROBOTIS-GIT/turtlebot3) |
| [Raspberry Pi Mouse](https://rt-net.jp/mobility/products/raspberry-pi-mouse) | [stackchan_raspimouse](stackchan_raspimouse/README.md) | [ROS 2](https://github.com/YusukeKato/raspimouse_python_ros2) · [Driver](https://github.com/YusukeKato/raspimouse_python_driver) |
| [RasPiGibbon](https://rt-net.jp/humanoid/raspberry-pi-gibbon) | [stackchan_raspigibbon](stackchan_raspigibbon/README.md) | [Driver](https://github.com/YusukeKato/raspigibbon_python_driver) |

## System overview

```mermaid
flowchart TB
    stackchan["StackChan"]
    subgraph pc["PC · ROS 2 Jazzy"]
        agent["micro-ROS Agent"]
        app["stackchan_friends"]
        agent <--> app
    end
    stackchan <-->|micro-ROS| agent
    tb3["TurtleBot3"] -->|Odometry| app
    mouse["Raspberry Pi Mouse"] -->|Odometry| app
    app <-->|ROS 2 PickAndPlace action| arm["RasPiGibbon · pick_server"]
```

## License

[Apache License 2.0](LICENSE)
