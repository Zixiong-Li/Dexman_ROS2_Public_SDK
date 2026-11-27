# diana_bringup

Diana 7 的 ROS 2 C++ 驱动节点。通过 `diana_api` 中的 `libDianaApi` 连接控制器，发布关节状态，并暴露规划运动、伺服流、轨迹 action、模式切换、碰撞与阻抗等接口。

本包**不发布 TF**。请用 `robot_state_publisher`（URDF + `joint_states`）生成 TF 树。

## 依赖包

| 包 | 作用 |
|---|---|
| `diana_api` | C/C++ SDK 头文件与动态库 |
| `diana_msgs` | 本驱动使用的 msg / srv |
| `diana_description` | URDF（可选，配合可视化） |

节点可执行文件：`diana_node`。

## 构建

若系统默认 Python 是 conda，请显式指定系统 Python。

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd /path/to/Dexman_ROS2_SDK
colcon build --packages-select diana_api diana_msgs diana_bringup \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
source install/setup.bash
```

## 运行

节点名：`robot_id` 非空时为 `diana7_{robot_id}`，否则为 `diana7`。私有话题/服务挂在该节点名下，例如 `/diana7_left/joint_states`。

```bash
# 单臂
ros2 launch diana_bringup diana.launch.py robot_id:=left robot_ip:=192.168.20.2

# 无真机，只创建 ROS 接口
ros2 launch diana_bringup diana.launch.py robot_id:=left connect_on_start:=false

# 直接跑节点（节点名默认为 diana7，需自行 remap 名称）
ros2 run diana_bringup diana_node --ros-args -p robot_ip:=192.168.20.2
```

多臂时每个进程使用不同的 `robot_id` 与 `robot_ip`，并用对应的 `joint_names`（如 `left_joint1` …）。

`dexman_control/launch/start.launch.py` 已改为 include 本包的 `diana.launch.py`。兼容参数名 `robot_id_arg`。

### 实机验证记录（2026-09-12）

右臂 `192.168.20.3` 的力控轨迹流程已经实机验证成功：笛卡尔阻抗接近、`wait_move()` 同步、TCP/tool `+X` 方向 10 N 力控、力控期间 ServoL 轨迹、正值 `updateForce()` 降力、等待后退出到笛卡尔阻抗以及抬笔均正常。降力、等待和模式恢复由调用方完成；`leave_force_mode` 只调用一次 SDK `leaveForceMode`。

此前遇到的 `joint_states` 全零、RViz 模型关节不对应、`enterForceMode`/`leaveForceMode` declined、`setCartImpeda` unknown error、以及 Python 日志 `TypeError` 的原因和处理方式，统一见 [Diana API 实机使用踩坑记录](../docs/Diana_API实机使用踩坑记录.md)。

右臂本机笛卡尔阻抗在 2026-10-27 确认推动时有回复力。启动和调参见下文「本机笛卡尔阻抗」；刚度低于关节摩擦时手感会像导纳，见踩坑记录第 13 节。

### 实机建议顺序

1. 启动节点并确认已连接
2. `release_brake`（成功后节点内会按 SDK 要求等待约 2 s）
3. `set_control_mode` 切到位置模式（或所需阻抗模式）
4. 再发 move / servo / `follow_joint_trajectory`

碰撞恢复通常需要 `clean_error` 再 `resume`。点动（`move_tcp` / `rotation_tcp` / `move_joint`）会一直运动，直到调用 `stop`。

### 重力补偿（关节空间导纳 v1）

当前是 **关节阻尼 + 控制器重力补偿**，不是笛卡尔导纳（没有 `Mẍ+Dẋ+KΔx=F_ext`）。不含手掌负载。安装姿态写在 launch 里。开启后占用运动权，FJT / servo / move 会被拒绝。`~/stop` 或 `~/hold_brake` 会关掉力矩环。

```bash
# 左臂，1 kHz。第一次建议 torque_scale:=0，托住机械臂再 release_brake
ros2 launch diana_bringup diana.launch.py \
  robot_id:=right robot_ip:=192.168.20.3 \
  enable_addmitance_controller:=true \
  admittance_torque_scale:=0.0
```

`robot_id` 非空时，未加前缀的 `joint_names` 会自动变成 `{id}_joint1`…，URDF 前缀与此一致。模型加载成功后日志会有 `Admittance loaded`；**再** `release_brake` 才会开 1 kHz 力矩环。

1. 启动节点，确认 Pinocchio 模型加载（日志里有 `g_base`）
2. 托住或吊住手臂，调用 `release_brake`；成功后节点会 `enableTorqueReceiver` 并启动 1 kHz 环
3. `sendTorque_rt` 经实机确认为附加力矩：`torque_scale:=0` 只发阻尼，由控制器补重力；不要设成 `1`（会把 Pinocchio 的 `g(q)` 再叠一层）
4. 对比日志里的 `initial gravity torque` 与 `~/joint_states.effort`

工业版公开 API **没有**「把 7 轴电机力矩设成绝对值、关掉内部重力」的接口（没有 `servoT` / `torqueJ` / 力矩模式）。`sendTorque_rt` 是附加力矩：`τ_电机 = 控制器（含重力）+ sendTorque_rt`。`scale=1` 会双重补偿，示教器报 `_interpolaterTorque failed![STOP1]`。`updateForce` 也不是无重力关节力矩，只是 `enterForceMode` 里改单方向接触力（N）。

### 本机笛卡尔阻抗

本机用 Pinocchio 在当前末端坐标系计算阻抗，经 `sendTorque_rt` 发附加力矩。末端是 URDF `tool0`，可用 `tool_offset`（`[x,y,z,rx,ry,rz]`，米 + 轴角）再固定偏一个坐标系。控制器继续做重力补偿，这条环不加 `g(q)`。它与示教器 `setCartImpeda` 是两条路径，也与关节导纳互斥，两个 launch 开关不能同时为 true。

误差写在当前末端系。平移是 `R^T (p_des − p)`。旋转是 `log(R^T R_des)` 的旋转向量，三个分量沿当前工具轴，不是欧拉角相减。`K`、`D` 是绝对系数。

```text
F = K_xyz ⊙ clamp(e_xyz) − D_xyz ⊙ v
M = K_rpy ⊙ clamp(e_rpy) − D_rpy ⊙ ω
τ = J_local^T [F; M] + 零空间项
```

`~/cartesian_impedance_state` 里的 `error` 是限幅前的末端误差，`wrench` 和 `torque` 是限幅后实际使用的量。平衡点话题 `~/cartesian_impedance_target` 只读 `pose`，基座系，米 + 轴角。

```bash
ros2 launch diana_bringup diana.launch.py \
  robot_id:=right robot_ip:=192.168.20.3 \
  enable_cartesian_impedance:=true
# 扶住手臂
ros2 service call /diana7_right/release_brake std_srvs/srv/Trigger {}
ros2 service call /diana7_right/start_cartesian_impedance std_srvs/srv/Trigger {}
```

`release_brake` 不会自动开环。`start` 把当时的正运动学位姿记为平衡点，并打开力矩接收。`~/stop`、`~/hold_brake` 或 `~/stop_cartesian_impedance` 停环并关掉力矩接收。环运行时 `wait_move`、规划运动、`enter_force_mode`、`enable_torque_receiver` 和 `send_torque_rt` 会被拒绝。

默认平移刚度 800 N/m，阻尼 `[80, 80, 80, 2.5, 2.5, 2.5]`。推开约 2 cm 回复力约 16 N，高于约 4 N·m 的关节摩擦，松手回到平衡点。约 5 cm 达到 40 N 力上限，再推不会继续变硬。旋转刚度 40 N·m/rad，力矩上限 8 N·m。觉得硬就降低对应轴刚度。误差上限要宽于 `max_force / K`，否则弹簧先被截断，回复力会再次掉到摩擦以下。

| 服务 | 类型 | 说明 |
|---|---|---|
| `~/start_cartesian_impedance` | `Trigger` | 记下当前正运动学位姿，`enableTorqueReceiver`，启动 1 kHz 环 |
| `~/stop_cartesian_impedance` | `Trigger` | 停环并 `enableTorqueReceiver(false)` |
| `~/set_cartesian_impedance` | `SetCartesianImpedance` | 更新 xyz、rpy 刚度阻尼。`set_target` 用基座系轴角位姿；`hold_current` 重新记下当前位姿。两个都为 true 会拒绝。环未运行时只能改增益 |

### 臂动力学与法兰负载辨识

采集前只启动待辨识的单臂。例如左臂：

```bash
source /opt/ros/jazzy/setup.zsh
source install/setup.zsh
ros2 launch diana_bringup diana.launch.py \
  robot_id:=left robot_ip:=192.168.20.2 \
  identification_output_root:=$HOME/.ros/diana_identification
```

采集由 `~/run_identification_trajectory` action 完成，原始数据直接来自 SDK `onState`，不经过
`joint_states`。采集期间临时请求 1 ms push，退出时恢复启动周期；`onState` 回调只复制到预分配
缓冲区，CSV/YAML 写盘在轨迹线程结束后执行。每次记录包含 `samples.csv`、`trajectory.csv` 和
`metadata.yaml`，默认写到 `~/.ros/diana_identification/<robot_id>/`。跟踪门禁按 SDK snapshot
时间戳，将参考轨迹延迟 `servo.lookahead_time + servo.time` 后再比较，避免把 `servoJ` 的正常
平滑相位滞后误判为跟踪失败；metadata 中的 `tracking_reference_delay_s` 记录实际补偿值。

本发布不带离线拟合工具。`~/run_identification_trajectory` 只执行受检轨迹并写出原始
`samples.csv`、`trajectory.csv` 与 `metadata.yaml`，不估计动力学或负载参数，也不会改写 xacro。

左右臂必须用不同的 `robot_id`、IP 和关节前缀分别采集，禁止同时激励。主要力矩信号是
`jointTorque`；`jointCurrent` 和 `jointForce` 仅随原始记录保存用于诊断。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `robot_id` | `''` | 节点名后缀；多臂必须不同 |
| `robot_ip` | `192.168.20.2` | 控制器 IP |
| `connect_on_start` | `true` | 启动时是否 `initSrv` |
| `push_period_ms` | `10` | `setPushPeriod` 周期（ms）。≤10（≥100 Hz）；`joint_states` 由 SDK `onState` 回调发布 |
| `joint_names` | `joint1` … `joint7` | `joint_states` 与轨迹关节名，须 7 个 |
| `servo.time` | `0.01` | `servoJ`/`servoL` 默认运动时间（s） |
| `servo.lookahead_time` | `0.1` | 默认前瞻时间（s），手册范围约 0.03–0.2 |
| `servo.gain` | `300.0` | 默认增益，手册范围约 100–2000 |
| `servo.scale` | `1.0` | `servoL` 默认平滑比例 |
| `servo.min_interval` | `0.005` | 伺服话题节流间隔（s） |
| `servo.reliable` | `false` | 是否使用可靠 `servo*_ex` |
| `goal_tolerance` | `0.01` | `follow_joint_trajectory` 终点关节误差（rad） |
| `identification.output_root` | `~/.ros/diana_identification` | 高频辨识原始记录根目录 |
| `identification.max_samples` | `600000` | 单次采集预分配样本上限；不足以覆盖轨迹时拒绝执行 |
| `identification.endpoint_velocity_tolerance` | `0.02` | 辨识轨迹首尾最大关节速度（rad/s）；超限时在任何运动前拒绝 |
| `admittance.enable` | `false` | 为 true 时加载 Pinocchio 模型，并在 `release_brake` 后启动 1 kHz 重力补偿 |
| `admittance.urdf_xml` | `''` | launch 展开的 `diana7.urdf.xacro`；本节点不发布 TF |
| `admittance.install_rpy` | 左臂 `[-1.04919817121, -0.698280688524, -0.372433749971]` | 读不到安装文件时的缺省。启动时按 `robot_id` 读取 `dexman_description/config/active_installation_params.xacro`；导纳与辨识采集元数据都使用这份 rpy。右臂缺省 `[1.05214067504, -0.692711003581, 0.362864230278]`。示教器 / `setGravAxis` 见 [docs/安装姿态.md](../docs/安装姿态.md) |
| `admittance.install_xyz` | 左臂 `[0.0, 0.10226963534, 0.421108247415]` | 与 rpy 同一份 xacro；重力只用 rpy。右臂缺省 `[0.0, -0.10226963534, 0.423400099967]` |
| `admittance.torque_scale` | `0.0` | 叠加到控制器力矩上的 `g(q)` 系数。Diana 的 `sendTorque_rt` 是**附加力矩**，控制器已在补重力，保持 `0`；设成 `1` 会双重补偿并容易急停 |
| `admittance.damping` | `[2, 2, 1, 1, 0.5, 0.5, 0.5]` | 关节阻尼 Nm·s/rad |
| `admittance.cycle_hz` | `1000` | 力矩环频率 |
| `admittance.send_duration` | `0.002` | `sendTorque_rt` 的 `t`（s） |
| `admittance.velocity_limit` | `3.0` | 超速则停环 |
| `cartesian_impedance.enable` | `false` | 加载模型。不在 `release_brake` 时自动开环，调用 `~/start_cartesian_impedance` |
| `cartesian_impedance.stiffness` | `[800, 800, 800, 40, 40, 40]` | 末端 xyz、rpy 刚度，N/m 与 N·m/rad |
| `cartesian_impedance.damping` | `[80, 80, 80, 2.5, 2.5, 2.5]` | 末端 xyz、rpy 阻尼，N·s/m 与 N·m·s/rad |
| `cartesian_impedance.nullspace_damping` | `[1, 1, 0.5, 0.5, 0.2, 0.2, 0.2]` | 七轴零空间阻尼 |
| `cartesian_impedance.nullspace_stiffness` | 全 0 | 拉回启动时关节姿态的刚度 |
| `cartesian_impedance.max_force` | `[40, 40, 40]` | 末端力限幅，N |
| `cartesian_impedance.max_moment` | `[8, 8, 8]` | 末端力矩限幅，N·m |
| `cartesian_impedance.max_linear_error` | `0.10` | 参与弹簧的平移误差上限，m |
| `cartesian_impedance.max_angular_error` | `0.40` | 参与弹簧的旋转误差上限，rad |
| `cartesian_impedance.tool_offset` | 全 0 | 相对 `tool0` 的固定末端，`[x,y,z,rx,ry,rz]` 轴角 |
| `cartesian_impedance.cycle_hz` | `1000` | 力矩环频率 |
| `cartesian_impedance.send_duration` | `0.002` | `sendTorque_rt` 的 `t`（s） |
| `cartesian_impedance.velocity_limit` | `3.0` | 任一关节超速则该周期发零附加力矩，连续失败后停环 |

Launch 对应参数还包括 `identification_output_root` 与 `identification_max_samples`。`joint_names`
可为 YAML 列表或逗号分隔字符串。导纳或笛卡尔阻抗开启时 launch 会把 `push_period_ms` 设为
`1`；辨识 action 会自行临时切换并恢复 push 周期。导纳和笛卡尔阻抗不能同时开启。

## 接口

以下名称均相对节点，例如节点 `diana7_left` 时话题为 `/diana7_left/joint_states`。

### 话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `~/joint_states` | `sensor_msgs/JointState` | 发布 | 7 轴 position / velocity / effort（力矩） |
| `~/servo_l` | `diana_msgs/ServoL` | 订阅 | 笛卡尔伺服流；`pose` 为 `[x,y,z,rx,ry,rz]`（m + 轴角）；`scale < 0` 用默认 |
| `~/cartesian_impedance_target` | `diana_msgs/ServoL` | 订阅 | 阻抗环运行时更新平衡点，只读 `pose`（基座系，m + 轴角） |
| `~/cartesian_impedance_state` | `diana_msgs/CartesianImpedanceState` | 发布 | 末端误差、限幅后的力/力矩、附加关节力矩、当前刚度阻尼 |

轨迹执行期间会丢弃伺服话题，避免抢控制权。伺服结束时请发停或调用 `~/stop`。

### Action

| Action | 类型 | 说明 |
|---|---|---|
| `~/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 按 `time_from_start` 线性插补，流式 `servoJ_ex`；支持取消（内部 `stop`） |
| `~/run_identification_trajectory` | `diana_msgs/RunIdentificationTrajectory` | 移到起点后流式执行受检轨迹，并高频记录 SDK snapshot；取消或安全门禁失败时 `stop` |

可对接 MoveIt。轨迹须包含全部 `joint_names`，顺序可不同。辨识 action 只负责确定性执行与
原始采集。runner 使用主机级互斥锁；同一台主机上另一只 Diana 正在执行辨识轨迹时，新请求会被拒绝，避免左右臂同时激励。

### 仪表盘服务（`std_srvs`）

| 服务 | 类型 | SDK |
|---|---|---|
| `~/release_brake` | `Trigger` | `releaseBrake` |
| `~/hold_brake` | `Trigger` | `holdBrake` |
| `~/clean_error` | `Trigger` | `cleanErrorInfo` |
| `~/resume` | `Trigger` | `resume` |
| `~/stop` | `Trigger` | `stop` |
| `~/wait_move` | `diana_msgs/WaitMove` | 等待 `getRobotState` 离开 running 后调用 `stop`，对应 SDK 手册 `wait_move()`；`timeout<=0` 不设超时 |
| `~/enable_collision_detection` | `SetBool` | `enableCollisionDetection` |
| `~/set_control_mode` | `diana_msgs/SetControlMode` | `changeControlMode` |
| `~/get_robot_snapshot` | `diana_msgs/GetRobotSnapshot` | 返回 SDK `onState` 最新一帧（含力矩），不经过 `joint_states` |

`set_control_mode`：`mode_name` 优先，`position` / `joint_impedance` / `cart_impedance`；否则 `mode` 为 `0/1/2`。

### 规划与点动

规划类服务在控制器**接受指令后立即返回**。`wait:=true` 时轮询 `getRobotState` 直到非 running；`timeout` 单位秒，`>0` 为超时上限。
伺服话题没有同步响应；如果下一步要切换控制所有权（例如 `enter_force_mode`），必须先调用 `~/wait_move`，不能只用 `sleep`。该服务会等待并执行 SDK 手册中 `wait_move()` 的最终 `stop()`。

| 服务 | 类型 | SDK |
|---|---|---|
| `~/move_j`、`~/move_j_to_target` | `diana_msgs/MoveJ` | `moveJToTarget` |
| `~/move_l`、`~/move_l_to_pose` | `diana_msgs/MoveL` | `moveLToPose`。`avoid_singular` 缺省 `false` |
| `~/move_j_to_pose` | `diana_msgs/MoveJToPose` | `moveJToPose` |
| `~/move_l_to_target` | `diana_msgs/MoveLToTarget` | `moveLToTarget`。`avoid_singular` 缺省 `false` |
| `~/move_l_to_pose_ex` | `diana_msgs/MoveLToPoseEx` | `moveLToPose_ex`。`constrain_type_name`：`none` / `locked_j3` / `locked_j7`；锁轴时 `constrain_value` 为该轴角度（rad）。`avoid_singular` 缺省 `false` |
| `~/move_tcp` | `diana_msgs/MoveTcp` | `moveTCP` |
| `~/rotation_tcp` | `diana_msgs/RotationTcp` | `rotationTCP` |
| `~/move_joint` | `diana_msgs/MoveJoint` | `moveJoint` |

位姿均为 `[x, y, z, rx, ry, rz]`（米 + 轴角）。`move_tcp` 方向：`direction` `0–5` 或 `direction_name`（`x_up` / `x_down` / `y_up` / `y_down` / `z_up` / `z_down`）。`move_joint` 的 `joint_index` 从 0 计；`direction_name` 为 `up` / `down`。

`avoid_singular` 是 SDK 3.4.0 加在直线运动上的奇异点避让开关。不填时 ROS 布尔值为 `false`，与升级前的运动行为一致。

### SDK 3.4.0

这组服务对应 `industry-v3.4.0.260605`。电源接口只适用于功能安全控制箱 CB-FS3.2T，且只在自动模式或协作模式生效。`power_on` 之后要在 30 s 内另调 `power_on_confirmation`；驱动不插入等待，也不代为确认。机械臂已有错误时 `power_on` 会失败。

暂停类接口在手册里标为弧焊专用，只能在控制器任务已暂停时使用。`wait` 缺省 `false`，指令被接受后即返回。

| 服务 | 类型 | SDK |
|---|---|---|
| `~/power_on` | `Trigger` | `powerOn` |
| `~/power_on_confirmation` | `Trigger` | `powerOnConfirmation` |
| `~/power_off` | `Trigger` | `powerOff` |
| `~/set_avoid_singular` | `SetBool` | `setAvoidSingular`。`data` 缺省 `false` |
| `~/get_avoid_singular` | `GetAvoidSingular` | `getAvoidSingular` |
| `~/set_safety_speed_limit` / `~/get_safety_speed_limit` | `Set/GetSafetySpeedLimit` | 关节速度长度 7，TCP/笛卡尔速度长度 6。C 头文件把第二组注释成 `[7]`，V3.4.0 Python 绑定分配 6 个 `double`，服务按 Python 绑定 |
| `~/get_tcp_quaternion` | `GetTcpQuaternion` | `getTcp_with_Quaternions`。`pose` 长度 7，顺序与 SDK 数组一致；手册未写出四元数分量顺序 |
| `~/add_tcp_pose` / `~/set_tcp_pose_by_name` | `TcpPoseByName` | `addTcpPose` / `setTcpPoseByTcpName`。位姿相对法兰，米 + 轴角。`tool_name` 为 1–255 字节 UTF-8。不能修改 `Flange` |
| `~/delete_tcp_pose_by_name` / `~/switch_tcp_pose_by_name` | `TcpName` | `deleteTcpPoseByTcpName` / `switchTcpPoseByTcpName` |
| `~/set_arm_type` / `~/get_arm_type` | `Set/GetArmType` | `setArmTypeWithIpAddr` / `getArmTypeByIpAddr`。`arm_name`：`unknown` / `left` / `right`，否则 `arm_type` 为 `0/1/2` |
| `~/pause_task` | `Trigger` | `pauseTask` |
| `~/get_pause_position` | `GetPausePosition` | `getPausePosition`，7 个关节角（rad） |
| `~/move_j_to_target_when_pause` | `PauseMoveJoints` | `moveJToTargetWhenPause`。速度 rad/s，加速度 rad/s² |
| `~/move_j_to_pose_when_pause` | `PauseMovePose` | `moveJToPoseWhenPause`。速度 m/s，加速度 m/s² |
| `~/move_l_to_target_when_pause` | `PauseMoveJoints` | `moveLToTargetWhenPause`。手册单位写成 rad/s、rad/s² |
| `~/move_l_to_pose_when_pause` | `PauseMovePose` | `moveLToPoseWhenPause`。速度 m/s，加速度 m/s² |

### 碰撞

| 服务 | 类型 | SDK |
|---|---|---|
| `~/is_collision` | `diana_msgs/IsCollision` | `isCollision` |
| `~/set_joint_collision` | `diana_msgs/SetJointCollision` | `setJointCollision`（7 轴 Nm） |
| `~/set_cart_collision` | `diana_msgs/SetCartCollision` | `setCartCollision`（六维力） |
| `~/set_resultant_collision` | `diana_msgs/SetResultantCollision` | `setResultantCollision` |
| `~/set_collision_level` | `diana_msgs/SetCollisionLevel` | `setCollisionLevel` |

`set_collision_level.level`：`0` 关闭；`1` 关节；`2` 笛卡尔；`4` TCP 合力；除 0 外可按位或。

### 阻抗

| 服务 | 类型 | SDK |
|---|---|---|
| `~/set_joint_impeda` / `~/get_joint_impeda` | `Set/GetJointImpeda` | 刚度[7]。SDK 3.4 阻尼比按关节。`damping_ratios` 长度 7 时使用它；留空则把 `damping_ratio` 复制到每个关节。读取时 `damping_ratios` 是全轴，`damping_ratio` 是第 1 轴 |
| `~/set_cart_impeda` / `~/get_cart_impeda` | `Set/GetCartImpeda` | 刚度[6]。阻尼比同样按轴，长度 6，空数组时复制单个 `damping_ratio` |
| `~/set_cart_impedance_coordinate_type` | `SetCartImpedanceCoordinateType` | `0` 基座，`1` 工具 |
| `~/get_cart_impedance_coordinate_type` | `GetCartImpedanceCoordinateType` | 同上 |
| `~/set_joint_locked_in_cart_impedance_mode` | `SetJointLockedInCartImpedanceMode` | 当前 SDK 仅第 3 轴（`joint_index=2`） |
| `~/get_joint_locked_in_cart_impedance_mode` | `GetJointLockedInCartImpedanceMode` | 是否锁轴 |

进入内置笛卡尔阻抗或力控前再设置锁轴选项。上表是控制器内置阻抗。本机计算的笛卡尔阻抗见「本机笛卡尔阻抗」。

### 力控与附加力矩

控制器内部已做重力补偿，这组接口按低频服务调用即可，不必在 ROS 2 里跑 1 kHz 环。`send_torque_rt` 是**附加力矩**，不是无重力绝对关节力矩。`update_force` 只改 `enter_force_mode` 里的单方向接触力（N）。开启期间占用运动权；`~/stop` / `~/hold_brake` 会退出力控并关掉用户侧力矩接收。导纳或本机笛卡尔阻抗环运行时，`enable_torque_receiver` 和 `send_torque_rt` 会被拒绝。本机阻抗的启动和调参见「本机笛卡尔阻抗」。

力控期间 `servo_l` 允许作为轨迹更新（用于“恒力 + 平面轨迹”等场景）；其它规划运动仍受 `motion_busy` 互斥保护。`~/leave_force_mode` 只解析退出模式并直接调用 SDK `leaveForceMode`。降力、等待、失败后的恢复、抬笔和后续模式切换由调用方负责。控制器因限位或碰撞已经退出力控时，重复的 `leaveForceMode` 可能被拒绝，此时本地力控占用不会清除。紧急 `~/stop` / `~/hold_brake` 会直接 `leaveForceMode(0)` 并清除该占用。

| 服务 | 类型 | SDK |
|---|---|---|
| `~/enter_force_mode` | `diana_msgs/EnterForceMode` | `enterForceMode`。`frame_type_name`：`base` / `tool`（自定义坐标系 SDK 暂不支持）；`frame_matrix` 空则单位阵；`force_direction` 长度 3；力 N，接近速度 m/s，最大偏移 m |
| `~/leave_force_mode` | `diana_msgs/LeaveForceMode` | 直接包装 `leaveForceMode`。`exit_mode_name` 与 `set_control_mode` 使用相同模式名。驱动不自动降力、等待、重试、`stop` 或追加 `changeControlMode` |
| `~/update_force` | `diana_msgs/UpdateForce` | `updateForce`。力控中改接触力大小，须 `>0`；`0` 不是 SDK 合法输入 |
| `~/enable_torque_receiver` | `SetBool` | `enableTorqueReceiver` |
| `~/send_torque_rt` | `diana_msgs/SendTorqueRt` | `sendTorque_rt`。7 轴附加力矩 Nm + `duration`（s，须 `>0`） |

### 运动学

| 服务 | 类型 | SDK |
|---|---|---|
| `~/forward` | `diana_msgs/ForwardKinematics` | `forward` |
| `~/inverse` | `diana_msgs/InverseKinematics` | `inverse` |
| `~/inverse_ext` | `diana_msgs/InverseExt` | `inverse_ext`（相对 `ref_joints` 最近解） |

`has_active_tcp:=false` 时使用控制器默认 TCP。

## 示例

```bash
# 解锁
ros2 service call /diana7_left/release_brake std_srvs/srv/Trigger

# 位置模式
ros2 service call /diana7_left/set_control_mode diana_msgs/srv/SetControlMode \
  "{mode_name: position}"

# 关节运动（接受后立即返回）
ros2 service call /diana7_left/move_j diana_msgs/srv/MoveJ \
  "{joints: [0.0, 0.5, 0.0, 1.5, 0.0, -1.0, 0.0], velocity: 0.5, acceleration: 0.5}"

# 直线运动（轴角位姿）
ros2 service call /diana7_left/move_l diana_msgs/srv/MoveL \
  "{pose: [0.35, 0.0, 0.6, 0.0, 3.14, 0.0], velocity: 0.1, acceleration: 0.2, wait: true, timeout: 30.0}"

# 关节伺服流（约 100 Hz）
ros2 topic pub -r 100 /diana7_left/servo_j diana_msgs/msg/ServoJ \
  "{positions: [0.0, 0.5, 0.0, 1.5, 0.0, -1.0, 0.0]}"

# 停止点动/伺服
ros2 service call /diana7_left/stop std_srvs/srv/Trigger

# 工具系 -Z 方向 20 N 力控（接近 0.05 m/s，最大偏移 0.1 m）
ros2 service call /diana7_left/enter_force_mode diana_msgs/srv/EnterForceMode \
  "{frame_type_name: tool, force_direction: [0.0, 0.0, -1.0], force_value: 20.0, max_approach_velocity: 0.05, max_allow_tcp_offset: 0.1}"

# 力控中改接触力
ros2 service call /diana7_left/update_force diana_msgs/srv/UpdateForce "{force_value: 10.0}"

# 退出力控，回到位置模式
ros2 service call /diana7_left/leave_force_mode diana_msgs/srv/LeaveForceMode \
  "{exit_mode_name: position}"

# 低频附加力矩（先使能接收器；duration 为保持时间）
ros2 service call /diana7_left/enable_torque_receiver std_srvs/srv/SetBool "{data: true}"
ros2 service call /diana7_left/send_torque_rt diana_msgs/srv/SendTorqueRt \
  "{torque: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], duration: 0.1}"
```

SDK 调用失败时，服务 `message` 中带 `formatError` 文本。返回值约定：C API `>= 0` 视为成功。

## 源码布局

```
diana_bringup/
  include/diana_bringup/   diana_sdk.hpp, diana_node.hpp, admittance_controller.hpp,
                           cartesian_impedance_controller.hpp,
                           dynamics_recorder.hpp, dynamics_capture_runner.hpp
  src/                     main.cpp, diana_sdk.cpp, diana_node.cpp, admittance_controller.cpp,
                           cartesian_impedance_controller.cpp,
                           dynamics_recorder.cpp, dynamics_capture_runner.cpp
  test/                    test_cartesian_impedance.cpp
  launch/diana.launch.py
```

给编码 agent 的约定见 [AGENTS.md](AGENTS.md)。

## ROS 2 Control 桥接模式

`ros2_control_mode` 默认为 `false`。使用新的 `start_ros2_ctrl.launch.py` 时设为 `true`，由 `diana_hardware` 通过 `~/ros2_control/servo_j`、`~/ros2_control/torque`、私有模式/力矩接收服务转发。此时原轨迹、ServoL、辨识与力控运动入口被禁用或拒绝，停止与抱闸仍可用。命令中断 0.2 s 后驱动停机，必须显式切换模式或重新激活才能恢复。

完整控制接口、附加力矩语义和启动方法见 [ROS 2 Control 与仿真](../docs/ROS2_Control与仿真.md)。
