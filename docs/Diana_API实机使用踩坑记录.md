# Diana API 实机使用踩坑记录

本文记录 Diana 7 工业版 API 在本仓库 ROS 2 驱动和力控轨迹流程中的**实机验证结论**。内容以当前 SDK 头文件和 C/C++ API 手册为准。力控轨迹流程的实机结论截至 2026 年 9 月 13 日。本机笛卡尔阻抗的刚度结论截至 2026 年 10 月 27 日。

相关入口：

- 驱动接口与启动方式：[diana_bringup/README.md](../diana_bringup/README.md)
- Agent 编码约定：[diana_bringup/AGENTS.md](../diana_bringup/AGENTS.md)


## API 使用中的关键坑

### 1. IP 修改不会热更新，IP 错时 `joint_states` 可能全部为 0

左右臂当前 IP 是：

```text
left  = 192.168.20.2
right = 192.168.20.3
```

如果硬件节点仍使用旧 IP，节点可能仍然存在、话题也可能存在，但没有收到真实 `onState` 数据，RViz 中的模型就会表现为关节全零或停在初始姿态。

修改 launch 或源码后必须完整停止并重新启动硬件节点。检查方法：

```bash
ros2 param get /diana7_right robot_ip
ros2 topic echo /diana7_right/joint_states --once
```

不要在旧进程仍然运行时只重新启动 RViz 或下游调用方。

### 2. RViz 的 Fixed Frame 不等于机器人控制器坐标系

RViz 应固定到 `world`，并发布：

```text
world -> base_link
```

机器人自身的关节模型仍通过 `base_link` 和 `joint_states` 计算。示教点可以记录为 `right_base_link`，播放前再在 `base_link` 下统一加 `+Z 1 cm`。

常见错误是把 RViz 的 Fixed Frame 设成 `right_base_link`，或者让业务包额外启动一套 RSP/关节状态发布器，导致模型与真机的 joint state 来源不一致。默认启动方式应复用硬件 launch 发布的 `robot_description` 和真实 `/joint_states`，业务包只发布 `world -> base_link` 静态 TF。

### 3. `joint_states` 的名字必须和 URDF 对应

多臂启动时，关节名需要带对应前缀，例如：

```text
right_joint1 ... right_joint7
left_joint1  ... left_joint7
```

如果驱动发布的是 `joint1 ... joint7`，而 URDF 使用 `right_joint1 ... right_joint7`，RViz 模型不会跟随真实关节。看到“模型与真机无法对应”时，先检查：

```bash
ros2 topic echo /diana7_right/joint_states --once
ros2 topic echo /joint_states --once
```

重点确认 `name[]` 与 URDF 的 joint name 完全一致，而不只是确认 position 数组有 7 个值。

### 4. 伺服接口没有同步完成语义，不能用 `sleep` 代替 `wait_move()`

`servoL`/`servoJ` 话题发布成功，只表示指令已经发给驱动，不能表示控制器已经释放运动任务。视觉上 TCP 已经到位时，SDK 仍可能认为运动插值器处于运行状态。

在切换控制所有权前必须：

```text
最后一条 ServoL
  -> /diana7_right/wait_move
  -> getRobotState() 离开 running
  -> stop()
  -> enterForceMode()
```

否则可能得到：

```text
on enter force mode service has been declined
enterForceMode failed: unknown error! (-1)
```

业务包的 `wait_move` 服务不是简单 wall-clock sleep，而是等待状态后执行 SDK 手册中的最终 `stop()`。力控已经激活后不能再调用 `wait_move`，应先退出力控。

### 5. `updateForce(0)` 不合法，退出前必须降到正的小值

Diana API 手册明确写明 `updateForce` 的力值必须大于 0。它不是“把力设为 0 并退出”的接口。

因此不要这样做：

```cpp
updateForce(0.0);  // 错误：SDK 合法范围不包含 0
leaveForceMode(...);
```

`~/leave_force_mode` 只调用一次 SDK `leaveForceMode`，不在驱动里降力或等待。调用方的退出顺序是：

```text
10.0 -> 9.0 -> ... -> 1.0 -> 0.1 N
等待控制器应用最后一次 updateForce
leaveForceMode(cart_impedance)
```

在最后一次 `updateForce` 后必须留出等待时间。实机验证中，直接快速调用 `leaveForceMode` 会报：

```text
on leave force mode service has been declined
```

调用方在成功切回阻抗后仍应再等待一段时间，避免立刻发送下一条抬升 ServoL。驱动不代为降力，也不代为等待。

### 6. `leaveForceMode` 被拒绝不一定代表第一次进入失败

以下情况都可能让 `leaveForceMode` 返回 declined：

- 最后一条 `ServoL` 的插值任务还没有完全释放；
- 力控达到最大偏移或内部限制后，控制器已经自动离开力控；
- 控制器正在完成力值更新或模式切换；
- 上层重复调用了退出服务；
- 退出后立即再次发送了阻抗运动，切换间隔太短。

调用方在 `leaveForceMode` 被拒绝时的恢复顺序是：

```text
updateForce() 降到正的小力
  -> 等待
  -> leaveForceMode(cart_impedance)
  -> 若仍失败：stop()
  -> waitUntilNotRunning()
  -> 等待
  -> changeControlMode(cart_impedance)
```

驱动只在 `leaveForceMode` 返回成功时清除 `force_mode_active_`。被拒绝时该标志保持为真，驱动不会自动 `stop` 或切换模式。紧急 `stop` / `hold_brake` 会调用 `leaveForceMode(0)` 并清除本地力控状态，即使这次 SDK 调用被拒绝。

### 7. 不要重复设置同一个阻抗模式或重复设置刚度

部分固件在已经处于笛卡尔阻抗时，再次调用 `setCartImpeda` 或重复 `changeControlMode(cart_impedance)` 会返回：

```text
setCartImpeda failed: unknown error! (-1)
```

因此当前力控流程遵循：

- 非力控阶段使用笛卡尔阻抗；
- 进入力控前不使用位控下压；
- `leaveForceMode(cart_impedance)` 负责正常恢复阻抗；
- 成功退出后不再重复调用同一个模式切换；
- 只有退出被拒绝且需要恢复时，调用方才调用 `changeControlMode(cart_impedance)`。驱动不会自动执行这一步。

如果确实需要改变阻抗参数，应在一次播放流程中显式配置一次，不要在每笔结束时重复配置。

### 8. C/C++ API 的成功返回值是 `>= 0`，不是 Python 的布尔语义

C API 大多数函数返回 `int`：

```text
>= 0  成功
< 0   失败
```

不能把 Python 手册中的 `True/False` 直接套到 C++，也不能把所有非零值都当失败。`getRobotState`、`isCollision` 等返回数据的接口需要按各自签名解释，不能统一套成功/失败判断。

### 9. `sendTorque_rt` 是附加力矩，不是绝对关节力矩

工业版公开 API 没有“关闭控制器重力补偿并直接设置 7 轴绝对电机力矩”的接口。正确理解是：

```text
电机最终力矩 = 控制器内部力矩（含重力补偿） + sendTorque_rt 附加力矩
```

当前导纳实现是关节空间阻尼。`admittance.torque_scale=0` 时让控制器负责重力补偿；设为 `1` 会把 Pinocchio 的重力项再次叠加，实机可能触发：

```text
_interpolaterTorque failed![STOP1]
ERROR_CODE_INTERPOLATE_TORQUE_ERROR
```

`updateForce` 与关节力矩无关，它只修改力控模式中单方向的接触力，单位是 N。

### 10. 释放抱闸后不要立刻假定驱动完全稳定

`releaseBrake` 成功后，SDK 手册要求保留约 2 秒等待。不能成功返回后马上连续发送模式、运动和力控接口。

推荐顺序：

```text
releaseBrake
  -> 等待约 2 s
  -> set/change control mode
  -> move/servo
```

### 11. `onState` 回调中不要再次调用 SDK 或发布 DDS

SDK 的 `onState` 是异步回调。回调中应只复制数据到受保护的 snapshot，并交给独立发布线程；不要在回调中：

- 再调用 `getRobotState`、`getSixAxiaForce` 等 SDK；
- 获取 API 互斥锁；
- 直接进行 ROS/DDS publish；
- 做耗时的数据写入。

否则可能死锁、阻塞 SDK 状态回调或降低状态频率。


### 12. ROS 2 Python logger 不能使用 `printf` 风格的位置参数

ROS 2 Jazzy 的 `RcutilsLogger.info()` 不是 Python `logging.Logger.info()` 的完全兼容实现。不要写：

```python
self.get_logger().info("value=%s", value)
```

应先格式化：

```python
self.get_logger().info(f"value={value}")
```

否则播放流程可能因为日志调用抛出 `TypeError` 而退出。

### 13. 本机笛卡尔阻抗的回复力要高于关节摩擦

打开 `sendTorque_rt` 之后，回复力来自附加力矩。本机笛卡尔阻抗在这台电脑上计算，控制律是末端坐标系里的 `τ = J_local^T (K⊙e − D⊙v)` 加零空间项，不加 Pinocchio `g(q)`。它与示教器 `setCartImpeda` 分开。关节导纳也不能同时开。`release_brake` 不会自动启动这条环；人扶住手臂松闸后，再调用 `~/start_cartesian_impedance`，平衡点取当时的正运动学。

2026-10-27 右臂：平移刚度 80 N/m、平移误差上限 0.03 m 时，弹簧在 2.4 N 饱和。关节摩擦约 4 N·m，推开后手臂停在新位置，手感与导纳相同。默认改为平移刚度 800 N/m、阻尼 `[80, 80, 80, 2.5, 2.5, 2.5]`、力上限 40 N、平移误差上限 0.10 m。推开约 2 cm 能感到回复力，约 5 cm 达到力上限。误差上限要宽于 `max_force / K`。先被误差上限截断时，再提高刚度也给不出超过摩擦的力。

用法、服务和参数表在 [diana_bringup/README.md](../diana_bringup/README.md) 的「本机笛卡尔阻抗」。

## 推荐的实机排障顺序

1. 确认旧的 `dexman_control` 进程已经停止。
2. 启动右臂并检查 `robot_ip=192.168.20.3`。
3. 检查 `/diana7_right/joint_states` 的 `name[]` 和 position 是否实时变化。
4. 检查 RViz Fixed Frame 为 `world`，TF 中存在 `world -> base_link`。
5. 检查当前控制模式为笛卡尔阻抗，不要让上一轮残留 position mode。
6. 发送最后一条接近 `ServoL` 后调用 `wait_move`，不要只 sleep。
7. 进入力控后确认 TCP snapshot 持续更新，并在连续稳定窗口内满足位置阈值。
8. 结束时由调用方先把力降到 `0.1 N` 并等待，再调用 `leave_force_mode`。驱动不会自动降力。
9. 若退出被拒绝，`force_mode_active_` 仍为真。调用方保留 `leaveForceMode` 的返回，并自行决定是否 `stop`、等待和 `changeControlMode`。
10. 确认恢复到笛卡尔阻抗后再抬笔和开始下一笔。

## 结论

当前力控轨迹流程的关键不是单独增加某一个 API 调用，而是保证控制器所有权切换的顺序和间隔：

```text
ServoL 完成并 wait_move
  -> enterForceMode
  -> 等待接触稳定
  -> ServoL 轨迹
  -> updateForce 正值降力
  -> 等待控制器稳定
  -> leaveForceMode(cart_impedance)
  -> 等待模式稳定
  -> 阻抗抬笔
```

该顺序由调用方执行。驱动的 `leave_force_mode` 不插入降力或等待。该顺序已经在 **2026 年 9 月 12 日** 的右臂实机力控轨迹流程中验证成功；降力和等待已从驱动中移出。
