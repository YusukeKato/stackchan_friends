# stackchan_friends

**StackChan Friends**

スタックチャンとさまざまなロボットを ROS 2 でつなぐパッケージ集です。

## TurtleBot3 と Raspberry Pi Mouse

| ロボット | 起動コマンド |
| --- | --- |
| TurtleBot3 | `ros2 run stackchan_turtlebot3 motion_face` |
| Raspberry Pi Mouse | `ros2 run stackchan_raspimouse motion_face` |

両パッケージは共通の `stackchan_robot_bridge` を使用します。
同じスタックチャンに接続するときは、どちらか一方を起動してください。

ロボットのオドメトリを読み、走行中はスタックチャンを笑顔にします。
モーターへの指令は送信しません。

| 方向 | トピック | 型 | QoS |
| --- | --- | --- | --- |
| 購読 | `/odom` | `nav_msgs/msg/Odometry` | best effort |
| 配信 | `/stackchan/face/expression` | `std_msgs/msg/String` | reliable |

前後速度の絶対値が 0.01 m/s または旋回速度の絶対値が 0.1 rad/s を超えると
`happy`、それ以外は `neutral` を送ります。最初の受信後、約1秒間入力が途絶えると
`neutral` に戻ります。表情は変化時のみ送信します。

### ビルドと起動

Ubuntu 24.04 と ROS 2 Jazzy を使用します。実機では対象ロボットの
オドメトリ配信と [StackChan の micro-ROS 接続](https://github.com/YusukeKato/stack-chan_micro-ros_arduino)
を先に起動し、各端末の ROS_DOMAIN_ID を合わせてください。

リポジトリのルートで実行します。

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 run stackchan_turtlebot3 motion_face
```

TurtleBot3 の入力は `ros2 topic info /odom` で型と配信元を確認できます。
複数台の環境では、対象のオドメトリだけを指定します。

```bash
ros2 run stackchan_turtlebot3 motion_face --ros-args -r odom:=/tb3/odom
```

1機種だけビルドする場合も共通パッケージが必要です。
例として `colcon build --packages-up-to stackchan_turtlebot3` を使えます。

### 実機なしで試す

3つの端末でそれぞれ `source install/setup.bash` を実行し、以下を順番に起動します。

```bash
# 端末1
ros2 run stackchan_turtlebot3 motion_face --ros-args \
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
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

## License

[Apache License 2.0](LICENSE)
