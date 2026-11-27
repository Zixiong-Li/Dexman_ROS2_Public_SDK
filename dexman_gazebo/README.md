# Dexman Gazebo Harmonic

在 ROS 2 Jazzy / Gazebo Harmonic 中运行双 Diana7 与 DexH13，通过 `gz_ros2_control` 提供与实机同名的 controller 接口。

```bash
ros2 launch dexman_control start_ros2_sim.launch.py
# 无界面
ros2 launch dexman_control start_ros2_sim.launch.py gui:=false
```

`dexman_gazebo/DexmanSimSystem` 提供关节位置伺服和附加力矩两种模式。机械臂位置模式使用有速度限幅的关节速度伺服；力矩模式在附加力矩上加模型重力，近似实机内部重力补偿。重力使用整个机器人 URDF，包含安装姿态、腕部传感器和手部惯性。这是控制接口与运动验证模型，不能替代真实关节摩擦、厂家阻抗和接触力标定。

手部的 13 个主动关节采用速度限幅为 1 rad/s 的理想位置执行器，逐物理步设置位置并补偿手部重力。该执行模型用于角度接口、轨迹和联动验证，不提供手部接触响应、电机或抓取动力学。

食指、中指、无名指的 joint4 跟随 joint3，`passive_multiplier` 默认 1.0，按被动关节限位裁剪。耦合由插件以每个物理步的关节位置/速度投影执行，是不传递腱绳或接触力的理想运动学约束；生成 Gazebo 的物理模型时移除 native mimic，避免 DART 不支持 mimic constraint 的报错，ROS 描述仍保留 mimic。真实硬件不使用该简化关系。

世界文件 `worlds/dexman.sdf` 提供地面、光照和 1 ms 物理步长。机器人固定在 world，沿用现有桌面与双臂标定安装参数。默认仿真关节初值只在仿真使用，真实启动使用设备当前反馈。首版不产生相机、腕部六维力或触觉传感器数据。

依赖安装、控制器切换和验证方式见 [ROS 2 Control 使用说明](../docs/ROS2_Control与仿真.md)。
