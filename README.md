# stackchan_friends

**StackChan Friends**

スタックチャンとさまざまなロボットを ROS 2 でつなぐパッケージ集です。

## stackchan_raspimouse

Raspberry Pi Mouse のオドメトリを読み、走行中はスタックチャンを笑顔にします。
モーターへの指令は送信しません。

| 方向 | トピック | 型 | QoS |
| --- | --- | --- | --- |
| 購読 | `/odom` | `nav_msgs/msg/Odometry` | best effort |
| 配信 | `/stackchan/face/expression` | `std_msgs/msg/String` | reliable |

前後速度の絶対値が 0.01 m/s または旋回速度の絶対値が 0.1 rad/s を超えると
`happy`、それ以外は `neutral` を送ります。最初の受信後、約1秒間入力が途絶えると
`neutral` に戻ります。表情は変化時のみ送信します。

### ビルドと起動

Ubuntu 24.04 と ROS 2 Jazzy を使用します。実機では Raspberry Pi Mouse の
オドメトリ配信と [StackChan の micro-ROS 接続](https://github.com/YusukeKato/stack-chan_micro-ros_arduino)
を先に起動し、各端末の ROS_DOMAIN_ID を合わせてください。

リポジトリのルートで実行します。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select stackchan_raspimouse
source install/setup.bash
ros2 run stackchan_raspimouse motion_face
```

入力名が異なる場合は `--ros-args -r odom:=/raspimouse/odom` のように指定します。

### 実機なしで試す

3つの端末でそれぞれ `source install/setup.bash` を実行し、以下を順番に起動します。

```bash
# 端末1
ros2 run stackchan_raspimouse motion_face --ros-args \
  -r odom:=/demo/odom -r stackchan/face/expression:=/demo/face

# 端末2
ros2 topic echo /demo/face std_msgs/msg/String

# 端末3
ros2 topic pub -r 5 /demo/odom nav_msgs/msg/Odometry \
  '{twist: {twist: {linear: {x: 0.2}}}}'
```

端末2に `happy` が表示されたら、端末3で Ctrl+C を押します。
約1秒後に端末2に `neutral` が表示されます。

### テスト

```bash
colcon test --packages-select stackchan_raspimouse
colcon test-result --verbose
```

## License

[Apache License 2.0](LICENSE)
