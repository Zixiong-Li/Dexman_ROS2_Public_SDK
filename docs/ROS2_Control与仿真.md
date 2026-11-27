# Dexman ROS 2 Control 与 Gazebo

## 范围与架构

新入口独立启动所需节点，不与原 `start.launch.py` 同时运行。原入口默认行为保留，旧应用仍可使用原驱动接口。

```text
JointTrajectory / PoseStamped / 附加力矩
                ↓
       controller_manager
                ↓
  diana_hardware / dexh13_hardware
                ↓ ROS 话题与服务
   diana_bringup / dexh13_hand
                ↓
             厂家 SDK
```

仿真时，controller_manager 由 Gazebo 内的 `gz_ros2_control` 插件创建，硬件后端换成 `dexman_gazebo/DexmanSimSystem`；不启动任何真实驱动。

新增包：`diana_hardware`、`dexh13_hardware`、`dexman_gazebo`。硬件包中的 xacro 复用 `diana_description` 和 `dexman_description`，继续使用现有双臂安装参数。真实 URDF 不加入被动关节 mimic；仿真才使用简化耦合。未修改安装标定结果。

## 依赖与构建

目标系统：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。

```bash
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros2controlcli ros-jazzy-gz-ros2-control ros-jazzy-ros-gz \
  ros-jazzy-pinocchio ros-jazzy-realtime-tools ros-jazzy-xacro
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to dexman_control \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

真实硬件还需既有厂家库、串口权限和相机依赖。`dexh13_hand` 的源码在 `dexh13_hand_ros2/` 子模块中，交付源码时需一起保留该子模块的修改。

## 启动

真实硬件：

```bash
ros2 launch dexman_control start_ros2_ctrl.launch.py
```

此入口启动两个 Diana 驱动、选定的两只 DexH13、controller_manager、robot_state_publisher、腕部六维力传感器和顶部 RealSense。默认 IP 为左 `192.168.20.2`、右 `192.168.20.3`，手串口为 `/dev/paxini/LEFT`、`/dev/paxini/RIGHT`，力传感器串口为 `/dev/left_sri`、`/dev/right_sri`。

硬件激活时会自动释放机械臂刹车、切位置模式并使能手部；位置命令从当前反馈开始，不做机械臂回零，也不执行手部 `initMotorPosition`。开始操作前应清理设备错误并确认工作空间。

可选参数：

```bash
ros2 launch dexman_control start_ros2_ctrl.launch.py \
  left_robot_ip:=192.168.20.2 right_robot_ip:=192.168.20.3 \
  enable_top_camera:=false enable_ft_sensors:=false
```

`left_hand:=none` / `right_hand:=none` 可分别省略手。当前 ROS 2 Control 入口支持 `dh13` 和 `none`。`publish_top_camera_cal:=true` 可加载既有的、已验证的顶部相机标定，默认关闭。

仿真：

```bash
ros2 launch dexman_control start_ros2_sim.launch.py
ros2 launch dexman_control start_ros2_sim.launch.py gui:=false
```

仿真整机的 `world→base_link` 默认沿 Z+ 偏移 **0.77 m**，Gazebo 与 ROS TF 使用相同偏移。可用 `simulation_z_offset:=0.77` 调整；真实硬件仍为 0，不修改双臂安装标定。

仿真参数有 `gui`、`paused`、`world`、`initial_positions_file`、`passive_multiplier` 和手型。`paused:=true` 时需先在 Gazebo 中恢复运行，controller 激活切换才会完成。仿真使用 `/clock`；应用应启用 `use_sim_time`。默认两臂 joint4 初值为 1.2 rad，其余为零；可用新的 `initial_positions_file` 覆盖。该配置只用于仿真。

两个入口均支持 `controllers_file`。全局 `/joint_states` 只由 joint_state_broadcaster 发布，私有驱动状态不直接混入全局话题。

## 控制接口

| 控制器 | 默认状态 | 输入 | 占用接口 |
|---|---|---|---|
| `joint_state_broadcaster` | active | — | 所有状态 |
| `left_arm_controller` / `right_arm_controller` | active | FollowJointTrajectory action 或 `~/joint_trajectory` | 7 个 position |
| `left_hand_controller` / `right_hand_controller` | 有对应手时 active | FollowJointTrajectory action 或 `~/joint_trajectory` | 13 个 position |
| `left_pose_controller` / `right_pose_controller` | inactive | `~/target_pose`：PoseStamped | 7 个 position |
| `left_torque_controller` / `right_torque_controller` | inactive | `~/commands`：Float64MultiArray | 7 个 effort |

机械臂关节名为 `left_joint1`…`left_joint7` 和 `right_joint1`…`right_joint7`，位置单位 rad，反馈速度 rad/s，反馈力矩 N·m。每手 16 个位置状态，按食指、中指、无名指、拇指的 joint1…4 命名。前三指 joint4 被动，不允许独立下发，拇指 joint4 主动；完整控制顺序见 `dexman_control/config/controllers.yaml`。

机械臂的三类控制器互斥。整臂切换，不能仅切换部分关节；严格切换示例：

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 control switch_controllers --strict --switch-timeout 15 \
  --deactivate left_arm_controller --activate left_pose_controller
# Pose → 附加力矩
ros2 control switch_controllers --strict --switch-timeout 15 \
  --deactivate left_pose_controller --activate left_torque_controller
# 附加力矩 → 关节位置
ros2 control switch_controllers --strict --switch-timeout 15 \
  --deactivate left_torque_controller --activate left_arm_controller
```

力矩控制器超时后已是 inactive，恢复时只使用 `--activate left_arm_controller`。右臂同理。硬件层转换通过停止、关闭力矩接收、改变模式、按需启用力矩接收执行；切换会从最新反馈或零附加力矩开始。

### 关节轨迹

每个轨迹 goal 必须提供该 controller 的全部关节。下面位置仅用于默认仿真初值的示例；真实设备目标应从当前反馈生成。

```bash
ros2 topic pub --once /left_arm_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  '{joint_names: [left_joint1, left_joint2, left_joint3, left_joint4, left_joint5, left_joint6, left_joint7], points: [{positions: [0.08, 0.0, 0.0, 1.2, 0.0, 0.0, 0.0], time_from_start: {sec: 3}}]}'
```

### Cartesian Pose

先激活对应 Pose 控制器，再以例如 25 Hz 发布 `PoseStamped` 到 `/left_pose_controller/target_pose`。必须每条消息填当前 ROS 时间、明确 frame_id，并提供单位四元数：

```python
msg.header.stamp = node.get_clock().now().to_msg()
msg.header.frame_id = 'left_base_link'
# msg.pose = 目标末端 left_tool0 的位姿
publisher.publish(msg)
```

根帧默认 `left_base_link/right_base_link`，末端默认 `left_tool0/right_tool0`。其他输入帧通过 TF 转换。输入应从当前末端位姿开始设置，四元数 `(0, 0, 0, 0)` 无效。消息过期、帧缺失、非有限值或四元数非法会被拒绝；默认 0.5 s 无有效更新保持最近关节位置命令。仿真消息必须使用仿真时钟。

实现采用带阻尼的局部 Jacobian 伺服，将 Pose 误差转换为关节位置，受关节限位和速度约束；默认末端线速度 0.05 m/s、角速度 0.3 rad/s、关节速度 0.5 rad/s，跟踪位置相对反馈最多领先 0.1 rad。它不提供碰撞规划或不可达目标的全局求解。`~/error` 的 TwistStamped 仅表达工具系 SE(3) 误差，**没有 Twist 命令输入**。模型、tool0 和实机几何应保持一致。

### 附加力矩

`effort` 是 Diana 的 `sendTorque_rt` **附加力矩**，不是绝对电机力矩。真实模式不能再叠加模型 `g(q)`，否则可能重复补偿。默认每轴允许 ±2 N·m，参数 `torque_limits` 可配置七轴限值。

激活后须在 0.2 s 内持续发送，建议 50 Hz。以下零附加力矩示例会让控制器保持自身的重力补偿语义：

```bash
ros2 topic pub --rate 50 /left_torque_controller/commands \
  std_msgs/msg/Float64MultiArray '{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}'
```

消息长度错误、非有限或超过配置限值时整条拒绝，不刷新 watchdog。超时输出零、controller 返回 ERROR 后退出到 inactive。重新使用需显式切换或激活。仿真端为附加力矩加上模型重力，以近似厂家内部补偿；不模拟真实关节摩擦、厂家阻抗或电机动态。

## 控制权、故障与限制

只有在新入口中，驱动才以 `ros2_control_mode=true` 运行，伺服、模式和附加力矩入口移至 `~/ros2_control/...`；原驱动的运动/力控入口被拒绝或禁用，防止绕过 controller_manager。旧入口中该参数仍默认 false。停止和抱闸服务仍可用于急停，但执行后须显式恢复模式或重新激活，不会自动恢复旧命令。

硬件插件检测反馈和 controller_manager 写入超时并请求停止。机械臂驱动另有 0.2 s 看门狗；手驱动另有 0.5 s 看门狗。硬件返回 ERROR 时需先恢复连接和反馈，再通过 controller_manager 生命周期恢复组件；必要时停止新入口、处理故障后重新启动。没有自动回零或自动故障复位。

手部仿真的 13 个主动关节使用限速的理想位置执行器，仅用于运动与接口验证，不用于接触力或抓取动力学评估。仿真被动关节采用 joint4 跟随 joint3 的简化耦合，默认倍率 1.0，并受关节限位裁剪。插件在每个物理步投影被动关节的位置/速度，属于理想运动学约束，暂不模拟腱绳或接触力传递。首版不模拟相机、六维力和触觉；这些真实传感器只在真实入口中启动。所有默认频率均为基于 ROS/DDS 的桥接频率，不承诺硬实时或厂家 1 kHz 力矩闭环。

## 验证

不连接实机的单元和模型检查：

```bash
colcon test --packages-select diana_hardware --event-handlers console_direct+
python3 -m pytest dexman_control/test/test_control_models.py
```

真实硬件插件也可连接 ROS 模拟驱动测试，脚本不加载厂家 SDK，也不连接设备：

```bash
python3 dexman_control/test/check_hardware_bridge.py
python3 dexman_control/test/check_simulation.py
```

两份脚本默认分别使用 ROS 域 92 和 91；可用 `--domain-id` 选择空闲域。测试前应确认所选域未被其他系统占用。桥接测试覆盖双方关节命令、13/16 关节映射、模式切换、附加力矩与失联停止。

端到端仿真回归脚本见 `dexman_control/test/check_simulation.py`，在已 source 工作空间的终端直接执行。它在独立 ROS 域启动无界面 Gazebo，完成轨迹、被动指节、Pose、附加力矩与 watchdog 检查后清理自己启动的进程。该脚本不启动真实硬件。

实机刹车释放、不同负载下的 ServoJ、模式切换和力矩行为仍需在现场验证；仿真通过不等同于这些项目已经实机验收。

## MoveIt 接入 ROS 2 Control

`dexman_moveit_ros2ctrl` 使用四个轨迹控制器的 FollowJointTrajectory action。
机械臂使用 position 命令和 position/velocity 状态；每只手只下发 13 个主动关节，
食指、中指、无名指的 joint4 在 SRDF 中标记为被动关节。
`ros2_controllers.yaml` 是控制管理器参数；`moveit_controllers.yaml` 是 MoveIt 的 action 映射，两者用途不同。
该包的控制管理器参数与 `dexman_control/config/controllers.yaml` 保持一致。

先启动仿真，再接入 MoveIt（包含 RViz）：

```bash
ros2 launch dexman_control start_ros2_sim.launch.py
ros2 launch dexman_moveit_ros2ctrl moveit.launch.py use_sim_time:=true
```

无界面时追加 `use_rviz:=false`。若修改了 `simulation_z_offset`，两个入口须传相同的值。
实机先启动 `start_ros2_ctrl.launch.py`，再启动 `moveit.launch.py use_sim_time:=false`。
单独启动规划节点也可用 `move_group.launch.py use_sim_time:=true`。
这几个 MoveIt 接入入口复用已运行的 controller_manager 和 robot_state_publisher。

也可一次启动仿真、控制器、MoveIt 和 RViz：

```bash
ros2 launch dexman_moveit_ros2ctrl demo.launch.py
```

`demo.launch.py` 默认仿真；不要与已运行的 `start_ros2_sim.launch.py` 重复启动。
规划时使用关节轨迹控制器；若已切到 Pose/力矩控制器，先切回相应 arm_controller 再执行 MoveIt 轨迹。

双手作为各自机械臂的末端执行器；`BothArm` 通过两个子组做关节规划，不配置单链 TRAC-IK。默认未启用 Octomap 传感器；需要感知避障时，请在 `sensors_3d.yaml` 配置真实存在的传感器话题。

`joint_limits.yaml` 已启用加速度上限，数值沿用既有 `dexman_moveit` 规划配置；默认速度、加速度缩放均为 0.1，供 MoveIt 的轨迹时间参数化使用。

仿真反馈读取时，机械臂只消除关节边界处 1e-9 rad 以内的浮点舍入误差；理想手部执行器将限位处 1e-3 rad 以内的物理解算穿透投影回边界，避免手指零位因小幅负数被 MoveIt 判为起始状态越界。更大的越界仍保留在状态反馈中。

手部规划组只显式包含 13 个主动关节，避免真实模型中没有 mimic 约束的被动关节被链接分组重新引入为规划自由度。仿真模式切换只在物理更新线程修改 Gazebo 实体组件，服务回调仅更新模式与待处理标志。
