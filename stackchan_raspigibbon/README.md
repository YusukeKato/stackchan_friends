# RasPiGibbon · Color Pick and Place

[Watch the voice-controlled pick and place demo on YouTube Shorts](https://youtube.com/shorts/AGj6DZv5jCw)

Face StackChan and RasPiGibbon toward each other on a level table. Place a solid red and a solid blue 30 mm cube between them, one in each half of the camera view, in either order. Keep other large red or blue objects out of view.

Touch StackChan’s head and ask 「赤はどこ？」 to hear which side the red cube is on. OpenAI interprets the request. The camera determines left or right locally.

Enable `ENABLE_CAMERA` and `ENABLE_TALK` in the [firmware](https://github.com/YusukeKato/stack-chan_micro-ros_arduino).
Build `stackchan_ros2` in `~/ros2_ws`, install Docker and set `OPENAI_API_KEY` for paid transcription and intent classification. Speech uses VOICEVOX:春日部つむぎ.

## Check the camera without moving the arm

Stop any existing talk node. From the repository root, run

```bash
source ~/ros2_ws/install/setup.bash
sudo apt install python3-opencv python3-numpy
colcon build --packages-up-to stackchan_raspigibbon
source install/local_setup.bash
ros2 launch stackchan_raspigibbon color_position.launch.py agent:=true voicevox:=true \
  params_file:="$PWD/stackchan_raspigibbon/config/scene.yaml"
```

Tune each color’s hue (`h`), saturation (`s`) and brightness (`v`) in [scene.yaml](config/scene.yaml).
To try a change while idle, run `ros2 param set /color_position hsv.blue.v "[40, 255]"` in another ROS 2 terminal. Save the values in the YAML file to keep them.

For a real lift, start the [ROS 2 action server on RasPiGibbon](hardware.md) and follow the safety checks.
