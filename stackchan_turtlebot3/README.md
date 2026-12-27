# TurtleBot3

StackChan smiles when TurtleBot3 moves (`motion_face`) or announces its direction in Japanese (`motion_voice`, VOICEVOX:春日部つむぎ).

Start TurtleBot3's `/odom` publisher and [StackChan's micro-ROS Agent](https://github.com/YusukeKato/stack-chan_micro-ros_arduino#talk) in the same ROS domain.
From the repository root, run

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to stackchan_turtlebot3
source install/local_setup.bash
ros2 run stackchan_turtlebot3 motion_face
```

For voice, enable `ENABLE_TALK` and run the following in a second terminal with `stackchan_ros2` sourced.
Then replace `motion_face` with `motion_voice` above.

```bash
env -u OPENAI_API_KEY ros2 launch stackchan_ros2 talk.launch.py voicevox:=true no_body:=true
```
