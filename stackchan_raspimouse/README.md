# Raspberry Pi Mouse · Motion Face

StackChan smiles when Raspberry Pi Mouse moves and returns to neutral when it stops.

Start the robot's `/odom` publisher and [StackChan's micro-ROS Agent](https://github.com/YusukeKato/stack-chan_micro-ros_arduino) in the same ROS domain.
From the repository root, run

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to stackchan_raspimouse
source install/local_setup.bash
ros2 run stackchan_raspimouse motion_face
```
