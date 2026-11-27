# qrby_hand

清瑞博源五指灵巧手的 ROS 2 串口驱动。协议来自《灵巧手-通信协议-V1.5》，串口收发逻辑对齐 `SerialHandController`（115200 8N1）。

## 接口

节点名：`qrby_hand_{side}`，例如 `/qrby_hand_left/...`。

| 名称 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `~/command` | `qrby_hand/HandCommand` | 订阅 | 6 电机目标角，单位 **度 0–90**：拇指旋转、拇指弯曲、食指、中指、无名指、小指 |
| `~/joint_cmd` | `sensor_msgs/JointState` | 订阅 | 弧度；可用 6 个电机名或 URDF `*_hand_jointN` |
| `~/joint_states` | `sensor_msgs/JointState` | 发布 | 默认 11 个 URDF 关节（电机耦合映射）；位置由 `F1` 实际角度查询更新 |
| `~/tactile` | `qrby_hand/Tactile` | 发布 | 五指各 16 个触觉点 + 归一化和 + 当前 6 电机角度（度，默认来自实际反馈） |
| `~/stop` | `std_srvs/Trigger` | 服务 | 急停 `0x20` |
| `~/resume` | `std_srvs/Trigger` | 服务 | 急停恢复 `0x30` |
| `~/set_force_control` | `qrby_hand/SetForceControl` | 服务 | 力控参数 `0x40` |
| `~/enable_force_control` | `std_srvs/SetBool` | 服务 | 力控启停 `0x4A` |

参数：`port`（当前机器左手默认 `/dev/left_hand`、右手默认 `/dev/right_hand`；可显式覆盖）、`baudrate`、`side`（`left`/`right`）、`prefix`、`rate`（默认 30 Hz）、`sensor_divisor`（默认 3000）、`read_angle_feedback`（默认 `true`）、`angle_query_timeout_ms`（默认 30）。节点每个周期先发送 `F1` 查询六个电机实测角度，再轮询触觉；若关闭反馈，则退回最近一次成功发送的目标角度。

## 运行

当前写字任务默认使用右手。直接启动单手 launch（不传参数）时，默认配置为：

```text
side=right
name=qrby_hand_right
prefix=right_
port=/dev/right_hand
```

如果需要启动左手，请显式传入 `side:=left name:=qrby_hand_left port:=/dev/left_hand prefix:=left_`。


```bash
# 当前写字任务：右手节点使用右手设备别名
ros2 launch qrby_hand hand.launch.py \
  name:=qrby_hand_right side:=right port:=/dev/right_hand prefix:=right_

# 当前机器两手设备映射：左手 /dev/left_hand，右手 /dev/right_hand
ros2 launch qrby_hand hands.launch.py
```

```bash
ros2 topic pub /qrby_hand_right/command qrby_hand/msg/HandCommand \
  "{angles: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

## udev

CH340 没有唯一序列号，**不能**按 `ttyUSB` 编号区分左右。按 USB 物理口绑到 `/dev/left_hand`、`/dev/right_hand`。

`--scan` 只打印，**不要**重定向到 `99-qrby-hand.rules`。

```bash
qrby_hand/udev/apply_udev.sh --scan
sudo qrby_hand/udev/apply_udev.sh --auto          # 离 left_sri 最近的 CH340 → 左手
# 或手动：
sudo qrby_hand/udev/apply_udev.sh --left /dev/ttyUSB3 --right /dev/ttyUSB1
```
