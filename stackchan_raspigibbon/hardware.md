# RasPiGibbon over ROS 2

Use ROS 2 Jazzy and the same `ROS_DOMAIN_ID` on both machines. Build the same revision on both whenever the action definition changes.

## On RasPiGibbon

Install the [Python driver](https://github.com/YusukeKato/raspigibbon_python_driver) in `~/raspigibbon_python_driver` and grant the user access to the USB serial port. From the repository root, run

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-serial
export PYTHONPATH="$HOME/raspigibbon_python_driver:$PYTHONPATH"
colcon build --packages-up-to stackchan_raspigibbon
source install/local_setup.bash
cp -n stackchan_raspigibbon/config/arm.yaml ~/arm.yaml
```

## Tabletop setup

![Top view of an example setup. The arm base axis is 280 mm from StackChan's camera. From the camera, the blue 30 mm cube is on the left and the red one is on the right.](tabletop.svg)

## Before moving

1. Set the colors, cube edge length and base-to-camera distance in [scene.yaml](config/scene.yaml). These settings do not change the arm path.
2. Use the [camera check](README.md) to verify both sides. Adjust `pick_windows` around the cube centers at the two fixed pickup points. The camera cannot detect obstacles.
3. On the Pi, check both pickup points, cube size, grip, lift and full return path against [arm.yaml](config/arm.yaml). Set `calibrated: true` in `~/arm.yaml` only after verifying them. Keep all five joints powered within 2° of standby.
4. Stop the camera check with Ctrl+C. Clear the workspace and keep a physical stop within reach. Voice and ROS requests can move the arm. Voice cancellation can be delayed and shutdown leaves torque enabled.

## Lift and return

On RasPiGibbon, start the action server in the same terminal. Only this process should own the serial port.

```bash
ros2 run stackchan_raspigibbon pick_server --ros-args --params-file "$HOME/arm.yaml" -p hardware:=true
```

On the PC, use the [camera check](README.md) terminal. Confirm one server is listed, then start voice control.

```bash
ros2 action info /raspigibbon/pick_and_place
ros2 launch stackchan_raspigibbon color_position.launch.py mode:=hardware \
  agent:=true voicevox:=true params_file:="$PWD/stackchan_raspigibbon/config/scene.yaml"
```

Say 「赤を持ち上げて」 to pick or 「止めて」 to request a stop. The model can misinterpret speech. If the PC stops acknowledging feedback for 1.5 seconds, the server attempts to hold position. After a fault or cancellation, check the arm and restore standby before restarting the server.
