# AGENTS.md — diana_bringup

编码 agent 修改本包时遵循此文件。用户向说明见 [README.md](README.md)，不要在这里重复整份接口表。

## 范围

本包是 **Diana 7 的 ROS 2 C++ 驱动**，通过 `diana_api` 的 C SDK（`DianaAPI.h` / `libDianaApi.so`）说话。不要改回 Python/ctypes。

实机 API 踩坑、控制权切换顺序和已验证的控制流程统一记录在：
[docs/Diana_API实机使用踩坑记录.md](../docs/Diana_API实机使用踩坑记录.md)。修改力控、伺服、阻抗或连接逻辑前必须先查阅。

相关包：

| 路径 | 职责 |
|---|---|
| `diana_api/` | 仅 vendored SDK：头文件、`.so`、CMake export `diana_api::diana_sdk` |
| `diana_msgs/` | 仅本驱动需要的 msg/srv，按需新增，不要预先铺全量 API |
| `docs/` | 手册 PDF 与 `Diana_API分类.md`，实现前对照签名与语义 |
| `diana_description/` | URDF；本节点不发布 TF |

未实现的 Diana API **先不要加**，除非用户点名。已实现集合以 README 接口表与 `DianaSdk` 声明为准。

## 源码地图

| 文件 | 职责 |
|---|---|
| `src/main.cpp` | `MultiThreadedExecutor`（8 线程）+ `DianaNode` |
| `src/diana_sdk.cpp` + `include/diana_bringup/diana_sdk.hpp` | SDK 包装：连接、互斥、错误格式化、C API 调用 |
| `src/diana_node.cpp` + `include/diana_bringup/diana_node.hpp` | ROS 参数、话题、服务、FJT action |
| `src/admittance_controller.cpp` + `include/diana_bringup/admittance_controller.hpp` | Pinocchio `g(q)` + 1 kHz `sendTorque_rt` 环 |
| `src/cartesian_impedance_controller.cpp` + `include/diana_bringup/cartesian_impedance_controller.hpp` | 本机末端笛卡尔阻抗，1 kHz `sendTorque_rt` |
| `src/dynamics_recorder.cpp` / `dynamics_capture_runner.cpp` | 辨识轨迹执行、高频 `onState` 原始采集与安全门禁 |
| `src/push_rate_probe.cpp` | 无 ROS 的 `onState` 到达间隔探针（`push_rate_probe [ip] [period_ms] [duration_s]`） |
| `launch/diana.launch.py` | 节点名 `diana7_{robot_id}`，解析 `joint_names` |

新增 SDK 函数：先在 `DianaSdk` 加方法，再在 `DianaNode` 挂 ROS 接口。不要从 node 直接调 `::servoJ` 等。

## 加一套新 API 的步骤

1. 对照 `diana_api/include/diana_api/DianaApiCommon.h` / `DianaApiSpecial.h` 的 **C++ 签名**（含默认参数顺序）。Python 手册语义可用，参数顺序以头文件为准。
2. 若现有 `std_srvs` / `diana_msgs` 不够，在 `diana_msgs/msg` 或 `srv` 增加接口，并写入 `diana_msgs/CMakeLists.txt` 的 `rosidl_generate_interfaces`。
3. `DianaSdk`：用已有 `lockedCall`（或同类加锁路径）调用 C API；成功判定为 **返回值 `>= 0`**；失败用 `formatError` / `getLastError` 填 `ApiResult.message`。
4. `DianaNode`：私有名 `~/snake_case`，对应 SDK 驼峰。服务回调里做长度校验（7 轴 / 6 维位姿）。
5. 规划运动若需等待完成：复用 `waitUntilNotRunning`（`getRobotState != 0`）；点动类默认不等待，靠 `stop` 结束。
6. 更新 README 接口表。不要把同一张表再抄进本文件。

消息约定：

- 关节：`float64[]`，长度必须为 7，单位 rad 或 rad/s。
- 位姿：`float64[6]` = `[x,y,z,rx,ry,rz]`，米 + **轴角**（不是 RPY）。
- 服务响应：`bool success` + `string message`。
- 伺服话题中 `<= 0` 的时间/增益字段表示使用节点参数默认值（`servoL.scale < 0` 才回落到默认）。

## 运行时约定

- 所有 C API（含 `getRobotState`）在 `DianaSdk` 互斥锁内调用。`onState` 的 snapshot 用单独的锁，禁止在回调里调 SDK、拿 API 锁或做 DDS `publish`。拷贝后投递到独立发布线程（只保留最新一帧），不要用 wall timer 代替推送。
- `setPushPeriod` 单位是 **ms**（手册示例 10 ms = 100 Hz）。`push_period_ms` 必须 ≤10，以保证 `joint_states` ≥100 Hz；失败则连接失败。
- 用 `strIpAddress` 传入当前 `robot_ip`；多臂靠多进程 + 不同 IP，不要在一个 `DianaSdk` 里管两台。
- `initSrv` 的 C 回调是函数指针：通过 IP → `DianaSdk*` 注册表分发。析构必须 `unregister` 再 `destroySrv`。
- `releaseBrake` 成功后保持约 2 s 延时（手册要求）。
- `follow_joint_trajectory` 用 `servoJ_ex` 按时戳线性插补；`motion_busy_` 为真时丢弃 `servo_j`/`servo_l`。取消时 `stop()`。
- 导纳是 **关节空间阻尼**，不是笛卡尔导纳：`τ = scale*g(q) − D⊙q̇`，`sendTorque_rt` 附加力矩。开启期间 `motion_busy_` 为真。`onState` 里仍然禁止调 SDK。Pinocchio 只出现在 `AdmittanceController`、`CartesianImpedanceController` 和 `PayloadIdentifier`。
- 本机笛卡尔阻抗不是 `setCartImpeda`。末端坐标系（`tool0` 加固定 `tool_offset`）里 `τ = J_local^T (K⊙e − D⊙v)`，再加零空间项。附加力矩里不加 `g(q)`。与导纳互斥，不在 `release_brake` 时自动启动；`~/start_cartesian_impedance` 才 `enableTorqueReceiver` 并把当前 FK 记为平衡点。xyz、rpy 增益运行中由 `~/set_cartesian_impedance` 更新。rpy 误差是当前末端轴上的旋转向量。回复力要高于约 4 N·m 的关节摩擦；安全限幅是 `max_force` / `max_moment`，误差钳位要宽于 `max_force / K`。实机结论见 API 实机记录第 13 节。
- 辨识采集（`dynamics_recorder.cpp` / `dynamics_capture_runner.cpp`）：`onState` 只向预分配缓冲区复制 snapshot 和当前命令，不得调用 SDK、DDS、Python/Figaroh 或做文件 I/O。采集临时请求 1 ms push，任何退出路径都必须恢复启动周期。主要拟合信号是 `jointTorque`；电流与 `jointForce` 仅诊断。CSV/YAML 在轨迹结束后写盘。runner 用 `/tmp/diana_identification_motion.lock` 做跨进程互斥，禁止左右臂同时激励。
- 离线 Figaroh/Pinocchio 拟合包不在本仓库。驱动仍保留原始采集 action。不要把采集结果自动写回 xacro。左右臂不得同时激励。
- 实机结论：空法兰负载应 `m≈0` 且 `rms≈rms_sub`（底噪约 4 Nm，摩擦）。六维力 **404.1 g** 用厂家质量，不要用关节力矩静力去估（信号小于底噪，辨识曾得到 0.05 kg）。法兰负载静力适合 **≥1–2 kg**。先臂后负载。
- **工业版 API 没有绝对关节力矩接口**（无 `servoT` / `torqueJ` / 力矩模式）。`mode_e` 只有 position / joint_impedance / cart_impedance。唯一的 7 轴力矩指令是 `enableTorqueReceiver` + `sendTorque_rt`，手册写成附加力矩：`τ_电机 = 控制器（含重力）+ sendTorque_rt`。实机：`admittance.torque_scale=0` 可拖；`=1` 把 Pinocchio `g(q)` 再叠一层，示教器 `_interpolaterTorque failed![STOP1]`（`ERROR_CODE_INTERPOLATE_TORQUE_ERROR`）。不要把 `updateForce` 当无重力关节力矩：那是 `enterForceMode` 之后改单方向接触力（N）。不要实现「关掉内部重力、直接设 τ」。
- 控制模式字符串：`position` / `joint_impedance` / `cart_impedance`。
- **实机验证结论（2026-09-12）**：右臂力控轨迹流程已成功。进入力控前必须用 `wait_move()` 同步最后一条 ServoL。`updateForce(0)` 不合法。退出前由调用方用正值 `updateForce()` 逐步降力到 `0.1 N`，并在降力、`leave_force_mode` 和后续运动之间保留等待。驱动的 `leave_force_mode` 只调用一次 SDK `leaveForceMode`，不降力、不等待、不重试。
- `leaveForceMode` 被拒绝时，驱动保持本地力控状态，不自动 `stop` 或 `changeControlMode`。调用方不能把 declined 当成已经退出；需要自己 `stop -> waitUntilNotRunning -> sleep -> changeControlMode(cart_impedance)`。紧急 `stop` / `hold_brake` 仍会立即 `leaveForceMode(0)` 并清除本地力控状态。详细原因和日志判断见 API 实机记录。
- `Environment.h` 已定义 `USE_JOINT_DAMP_RATIO` / `USE_CART_DAMP_RATIO`，阻抗用 `setJointImpeda` / `setCartImpeda`（刚度数组 + **逐轴阻尼比数组**，关节 7、笛卡尔 6）。SDK 3.4 不再接受单个 `double` 阻尼比。不要用旧的 `setJointImpedance`。ROS 服务在 `damping_ratios` 为空时把单个 `damping_ratio` 复制到每一轴。
- Launch/CMake：conda 下构建加 `-DPython3_EXECUTABLE=/usr/bin/python3`；ROS 依赖用现代 target（`rclcpp::rclcpp`，不要 `ament_target_dependencies`）。
- 可执行文件 RPATH：`$ORIGIN/..`，以便找到 `install/.../lib/libDianaApi.so`。
- 目标发行版是 **ROS 2 Jazzy**。不要使用 Lyrical/Rolling 才有的接口字段（例如 `FollowJointTrajectory` Feedback 的 `index`）。

## 不要做的事

- 不要实现用户未要求的 IO、力控、路径、程序、航点等 API。
- 不要在本包发布 TF 或 robot_description。
- 不要把 Python 手册里的 `True/False` 直接当成 C 返回值；C 侧以 `int`、`>= 0` 为成功（`getRobotState` / `isCollision` / `getCartImpedanceCoordinateType` 等返回值本身即数据的函数除外，按头文件语义处理）。
- 不要在 SDK 错误回调里 `sleep`。
- 不要扩大 `diana_api` 的安装范围以外的改动，除非链接/头文件导出坏了。
