# ROS 2 Control 实机启动故障记录

## DexH13 控制器激活时设置控制模式失败

记录日期：2026-11-12。用户反馈：应用本次修复后，真机测试通过。

### 现象

运行实机 ROS 2 Control 入口时，左右手硬件桥接节点报错：

```text
[left_dexh13_system_bridge]: /ros2_control/set_control_mode: 设置控制模式 失败
[right_dexh13_system_bridge]: /ros2_control/set_control_mode: 设置控制模式 失败
[controller_manager]: Could not switch controllers since prepare command mode switch was rejected.
```

随后 spawner 报整组控制器激活失败。该组包括 `joint_state_broadcaster`、
`left_arm_controller`、`right_arm_controller`、`left_hand_controller` 和
`right_hand_controller`。左右手各有 13 个主动关节的 `position` 命令接口。

### 原因

硬件插件在两个阶段调用了同一个启动函数：

1. 硬件生命周期激活：设置 `position` 模式，然后使能电机。
2. 手控制器申请关节命令接口：再次设置 `position` 模式，再次使能电机。

厂家 SDK 的 `DexH13ControlImpl::setMotorControlMode()` 会先检查电机是否使能。
电机已使能时直接返回失败，即使请求的模式与当前模式相同。因此，第二阶段的重复设置
使硬件拒绝接口切换。控制器使用 `--activate-as-group` 激活，手部失败会导致整组激活失败。

### 修复后的行为

- `dexh13_hardware` 在硬件激活时设置位置模式并使能电机；手控制器激活时只确认电机使能。
  停止手控制器会禁能，重新激活时恢复使能，并以当前关节反馈作为位置命令起点。
- `dexh13_hand` 的 `Dexh13Sdk::setMode()` 在连接和固件升级状态检查通过后，读取当前模式。
  请求当前模式时直接成功，避免向厂家 SDK 重复写入。
- 请求其他模式时，电机已使能会返回“切换控制模式前必须先下使能电机”；电机未使能时调用
  厂家 SDK。SDK 返回的实际设置失败继续向调用方报告。

相关实现：

- [硬件插件](../dexh13_hardware/src/dexh13_system.cpp)
- [驱动 SDK 包装层](../dexh13_hand_ros2/src/dexh13_sdk.cpp)
- [左右手激活回归测试](../dexh13_hardware/test/test_activation.cpp)

### 验证记录

2026-11-12 完成以下验证：

- `dexh13_hand`、`dexh13_hardware` 编译安装通过。
- 左右手各 3 项插件测试，共 6 项通过：首次激活及停止后重新激活、初始模式设置失败的传递、
  控制器使能失败的传递。模拟驱动严格复现厂家 SDK 在电机使能后拒绝设置模式的行为。
- SDK 包装层隔离检查共 8 项通过，覆盖连接检查、同模式重复请求、已使能时切换模式、
  未使能时切换模式、SDK 写入失败和无效模式。这些检查使用设备通信替身。
- 用户确认修复后真机测试通过。控制器停止后重新激活及各失败分支的逐项验证结果来自自动化测试。

回归测试运行方式（工作区已构建并加载环境）：

```bash
colcon test --packages-select dexh13_hardware
colcon test-result --test-result-base build/dexh13_hardware --verbose
```

### 更新后启动

驱动源码位于 `dexh13_hand_ros2` 子模块；更新代码时应同步子模块版本。
在已完成依赖构建的工作区内执行：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select dexh13_hand dexh13_hardware \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch dexman_control start_ros2_ctrl.launch.py
```

已有启动进程需要先退出，重启后才能加载新的驱动和硬件插件。使用 Zsh 时，将上述环境脚本
替换为对应的 `setup.zsh`。设备 IP、串口和可选传感器参数沿用现场配置。

启动后可查看控制器状态：

```bash
ros2 control list_controllers --controller-manager /controller_manager
```

默认启用双手时，上述 5 个控制器应为 `active`。机械臂 Pose 和力矩控制器默认保持 `inactive`。
完整启动和控制说明见 [ROS 2 Control 与 Gazebo](ROS2_Control与仿真.md)。
