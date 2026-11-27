# DexH13 ROS 2 Control

`dexh13_hardware/Dexh13System` 将 ROS 2 Control 关节位置命令转发给现有 `dexh13_hand` 驱动（源码目录 `dexh13_hand_ros2`）。不直接调用手部 SDK，不执行初始化回零。

每手提供 **13 个 position 命令接口和 16 个 position 状态接口**。食指、中指、无名指的 joint4 是被动关节；拇指四个关节都主动。发给驱动的 16 元素消息中，三个被动槽位取最新实际反馈。控制器 YAML 的 joints 顺序为食指、中指、无名指、拇指，跳过前三指的 joint4。

`urdf/dexh13.urdf.xacro` 引用 `dexman_description/robots/dh13/dh13.urdf.xacro`，`dexh13.ros2_control.xacro` 定义硬件接口。真实模式无 mimic，保留三个被动关节的独立实际反馈；仿真模式由组合描述加入可配置的简化耦合。

默认转发 30 Hz；反馈超时 0.5 s 或 controller_manager 写入超时 0.2 s，硬件请求禁能。驱动本身还有 0.5 s 看门狗。硬件激活时设置 position 模式并使能电机；启动手控制器时只确认使能，不重复设置模式。停止手控制器会禁能，重新激活时恢复使能，并从反馈位置开始。厂家 SDK 禁止在电机使能时设置控制模式，即使目标模式未变也会返回失败。

完整启动和控制示例见 [ROS 2 Control 使用说明](../docs/ROS2_Control与仿真.md)。

2026-11-12：控制器激活时重复设置模式导致启动失败的问题已修复，用户确认真机测试通过。故障原因、回归测试和更新步骤见 [实机启动故障记录](../docs/ROS2_Control实机启动故障记录.md)。
