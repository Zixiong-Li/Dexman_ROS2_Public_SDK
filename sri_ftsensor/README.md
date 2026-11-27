# sri_ftsensor

宇立 / SRI **M4313M1A** 六维力 ROS 2 驱动。传感器上电后按 RS485 主动上传，频率 250 Hz。

通信参数（手册表 2.4.1）：**230400 bps，偶校验，8 数据位，1 停止位**。

## 数据帧

12 字节，手册 2.4.1：

| 字段 | 内容 |
|---|---|
| Header | `0xAA 0x55` |
| 载荷 9 B | Fx/Fy/Fz 各 14 bit，Mx/My/Mz 各 10 bit，大端位流，最高位为符号，倍率 10 |
| CRC | 只校验 9 字节载荷，多项式 `0x8C`（X^8+X^5+X^4+1） |

力范围约 ±819.1 N，力矩约 ±51.1 N·m。

## 接口

节点名：`sri_ftsensor_{side}`。

| 名称 | 类型 | 说明 |
|---|---|---|
| `~/wrench` | `geometry_msgs/WrenchStamped` | Fx,Fy,Fz (N) 与 Mx,My,Mz (N·m)，`frame_id` 默认 `left_sensor_link` / `right_sensor_link` |
| `~/tare` | `std_srvs/Trigger` | 把当前读数记为零偏 |
| `~/clear_tare` | `std_srvs/Trigger` | 清零偏 |

参数：`port`（默认 `/dev/left_sri`）、`baudrate`（230400，launch 参数名 `ft_baudrate`，避免和灵巧手的 115200 冲突）、`frame_id`。

## 运行

```bash
ros2 launch sri_ftsensor ftsensor.launch.py side:=left port:=/dev/left_sri frame_id:=left_sensor_link
ros2 launch sri_ftsensor ftsensors.launch.py
```

```bash
ros2 topic echo /sri_ftsensor_left/wrench
ros2 service call /sri_ftsensor_left/tare std_srvs/srv/Trigger
```

## udev

```bash
# 源码树
sudo sri_ftsensor/udev/apply_udev.sh
# 或安装后
sudo $(ros2 pkg prefix sri_ftsensor)/share/sri_ftsensor/udev/apply_udev.sh
```

规则按 FTDI 序列号绑 `/dev/left_sri`、`/dev/right_sri`。换适配器时改 `ATTRS{serial}`。
