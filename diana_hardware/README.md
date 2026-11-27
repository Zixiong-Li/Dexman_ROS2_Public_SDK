# Diana ROS 2 Control

`diana_hardware/DianaSystem` 通过 ROS 话题和服务转发到 `diana_bringup`，不建立第二条 Diana SDK 连接。目标环境是 ROS 2 Jazzy。完整双臂、双手与仿真启动方式见 [ROS 2 Control 使用说明](../docs/ROS2_Control与仿真.md)。

每臂导出 7 个 `position` 和 7 个 `effort` 命令接口，以及每关节 `position/velocity/effort` 状态。`effort` 的单位是 N·m，语义是厂家 `sendTorque_rt` 的**附加力矩**；控制器内部仍补偿重力。位置与力矩接口必须整臂切换，禁止同时占用。

包内还提供两个 controller 插件：

- `diana_hardware/PoseController`：订阅 `~/target_pose`（`geometry_msgs/PoseStamped`），使用 Pinocchio 阻尼最小二乘运动学产生关节位置命令，再由硬件转发 `ServoJ`。支持 TF 坐标变换，默认根帧 `left_base_link/right_base_link`，末端 `left_tool0/right_tool0`。输入必须包含有效帧、近期时间戳和单位四元数。默认 0.5 s 未更新则保持最近关节位置命令。`~/error`（`TwistStamped`）发布末端坐标系中的 SE(3) 误差，线性部分单位 m、角部分单位 rad；它不是 Twist 控制输入。该插件是有速度和位置限幅的局部 Pose 伺服，不提供避障或全局路径规划。
- `diana_hardware/AdditionalTorqueController`：订阅 `~/commands`（`std_msgs/Float64MultiArray`），数据顺序为配置中的七个 joints。默认每轴限幅 2 N·m；非有限值、长度错误或超限消息被拒绝，不刷新有效命令时间。默认 0.2 s 超时输出零并使 controller 进入 inactive，需要显式重新激活。

`urdf/diana.urdf.xacro` 是引用 `diana_description` 的单臂包装；`diana.ros2_control.xacro` 可嵌入其他组合模型；`dexman.ros2_control.urdf.xacro` 是完整 Dexman 控制描述，同时引用手部硬件包。`hardware_backend=real|gazebo` 选择真实桥接或仿真插件。

硬件桥接在独立 executor 上处理 ROS 通信；`read/write` 交换本地缓存。默认机械臂命令转发 100 Hz、反馈超时 0.1 s、controller_manager 写入超时 0.2 s。超时使硬件返回 ERROR，并在独立线程调用停止服务。驱动端另有 0.2 s 指令看门狗，防止 controller_manager 退出后遗留命令。启动只释放刹车并保持反馈位置，不回零。
