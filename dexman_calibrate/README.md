# dexman_calibrate

本包把三类操作分开，标定 launch **只启动 AprilTag 检测和 easy_handeye2**，不会重复启动机器人或相机硬件。标定板是 AprilTag **36h11、ID 0**，黑色方块外边长 **0.20 m**（20 cm，量到黑边与白边的交界，不是白边外沿）。检测结果发布为 `apriltag_marker_top`：

```bash
ros2 launch dexman_calibrate left_arm_calib.launch.py
ros2 launch dexman_calibrate right_arm_calib.launch.py
ros2 launch dexman_calibrate top_camera_calib.launch.py
```

左右安装标定分别使用 `left_arm_handeye` / `right_arm_handeye`，结果默认由 easy_handeye2 保存为：

```text
~/.ros2/easy_handeye2/calibrations/left_arm_handeye.calib
~/.ros2/easy_handeye2/calibrations/right_arm_handeye.calib
```

顶部相机移动后只做独立外参标定，默认以左臂为参考：

```bash
ros2 launch dexman_calibrate top_camera_calib.launch.py
# 选择右臂作为可信参考
ros2 launch dexman_calibrate top_camera_calib.launch.py reference_arm:=right
```

该 launch 使用 `robot_base_frame:=base_link`；选择右臂时自动使用
`right_link7`，默认左臂使用 `left_link7`。如需特殊 TF 命名，也可以显式覆盖
`robot_base_frame` 和 `robot_effector_frame`。`publish_result:=true` 才会在标定文件
生成后发布 `base_link -> camera_top_link`。

如需在当前进程发布已经确认有效的 `base_link -> camera_top_link` 结果，显式传入 `publish_result:=true`；不要把这个结果用于双臂安装求解。

## 图像话题与 AprilTag 配置（重点）

**手眼标定误差异常时，第一优先级是确认 `apriltag_ros` 看到的是矫正后的图像。**
`apriltag_ros` 只用 `CameraInfo.P` 做位姿，忽略畸变系数 `D`。本项目此前出现大误差的一个
关键排查结论是：不能把 RealSense 的原始图像当作已经矫正的图像使用。

当前 `config/marker.yaml` 的默认配置为：

```yaml
image_topic: /camera/camera_top/color/image_raw
camera_info_topic: /camera/camera_top/color/camera_info
image_is_rectified: false
```

`/camera/camera_top/color/image_raw` 含镜头畸变，因此 `image_is_rectified` 必须为
`false`。此时 launch 会先启动 `image_proc` 的 `top_camera_rectify`，把原图矫正成
`/camera/camera_top/color/image_rect`，再让 `/apriltag` 订阅这张矫正图。`camera_info`
必须和图像在同一命名空间，因为 `apriltag_ros` 按图像话题自动订阅旁边的 `camera_info`。

只有当图像话题本身已经是矫正结果（例如
`/camera/camera_top/color/image_rect_color`，以 `ros2 topic list` 为准）时，才把
`image_is_rectified` 设为 `true`。这时不再启动第二次矫正，`/apriltag` 直接订阅该话题。

不要使用以下组合：

```text
/camera/camera_top/color/image_raw + image_is_rectified=true
```

这会把未矫正的 `image_raw` 直接交给 `apriltag_ros`。修改图像话题后必须同步修改
`image_is_rectified`，并重启标定 launch。标定和精度评估必须使用同一套图像话题、
CameraInfo、tag family、ID、边长和 TF；不能用一套配置采样、再用另一套配置评估。

换板之后，旧的 ArUco `.calib` 和桌面平面 YAML 不能继续用，需要重新采样。

标定启动后，用下面的命令确认**实际运行中的话题和参数**，不要只检查 launch 源码：

```bash
ros2 topic list | grep camera_top
ros2 topic info /camera/camera_top/color/image_raw
ros2 topic info /camera/camera_top/color/image_rect
ros2 param get /apriltag family
ros2 param get /apriltag size
ros2 param get /apriltag tag.ids
```

`image_is_rectified: false` 时，`/top_camera_rectify` 和 `/apriltag` 都应该在运行，并且
`/apriltag` 的 `image_rect` 订阅必须是 `image_rect`，不能是 `image_raw`。如果发现图像
类型和矫正标志不匹配，应删除或另存本次可疑的旧 `.calib`，修正配置后重新采样和计算。
旧结果不会因为修改参数而自动变成有效结果。建议在应用 `installation_profile.yaml`
之前，先运行对应的 `left_arm_evaluate.launch.py` 或 `right_arm_evaluate.launch.py`
检查误差。

另外，左右臂手眼标定时 AprilTag 板必须刚性固定在**当前被标定机械臂的末端**；板放在桌面上
只能用于 `table_plane.launch.py` 的桌面平面标定，不能用于 arm hand-eye 标定。相机驱动、
机器人 TF 和 CameraInfo 需要在启动标定 launch 前已经运行。`apriltag_marker_top` 的父坐标系
是图像消息里的光学坐标系，`camera_top_link` 到该光学坐标系的 TF 由相机驱动发布。

## 手眼标定精度评估

标定完成后可以分别使用 easy_handeye2 evaluator 检查实时 TF 与保存的标定结果是否一致：

```bash
ros2 launch dexman_calibrate left_arm_evaluate.launch.py
ros2 launch dexman_calibrate right_arm_evaluate.launch.py
```

两个 launch 默认分别加载 `left_arm_handeye` 和 `right_arm_handeye`。除了 AprilTag
检测和 evaluator，它们还会发布对应的已保存 hand-eye 结果，用于将机器人 TF
树与相机/marker TF 树连接起来；不会启动机器人或相机驱动。运行前应确保机器人
TF、顶部相机和相机内参话题已经可用。评估时不要同时启用
`dexman_control/start.launch.py` 的 `publish_top_camera_cal:=true`，避免同时发布
两条不同的 `base_link -> camera_top_link` 关系。

## 桌面平面

把 AprilTag 36h11 ID 0（黑色方块外边长 20 cm）固定在桌面上，确保顶部相机驱动已经启动，然后采集：

`table_plane.launch.py` 会启动 marker 检测节点，但不会启动相机驱动。

```bash
ros2 launch dexman_calibrate table_plane.launch.py \
  output:=~/.ros2/dexman_calibrate/table_plane.yaml \
  marker_to_table_offset_m:="[0.0, 0.0, 0.0]"
```

`marker_to_table_offset_m` 是**标记原点到桌面平面点的向量，使用 marker 坐标系表达**。如果板的 marker 中心不在桌面平面上，必须填写实际偏移，不能默认当成零。

## 生成和应用安装参数

```bash
ros2 run dexman_calibrate generate_installation_params \
  --left-handeye ~/.ros2/easy_handeye2/calibrations/left_arm_handeye.calib \
  --right-handeye ~/.ros2/easy_handeye2/calibrations/right_arm_handeye.calib \
  --table-plane ~/.ros2/dexman_calibrate/table_plane.yaml \
  --output ~/.ros2/dexman_calibrate/installation_profile.yaml

ros2 run dexman_calibrate apply_installation_params \
  --input ~/.ros2/dexman_calibrate/installation_profile.yaml
```

求解器会把 `eye_on_base` 的原始结果转换为相机坐标中的基座原点，使用桌面平面构造 `base_link`，再重建：

- 左右基座连线在桌面平面内的投影与 `base_link` 的 Y 轴平行；
- 左臂为 `+Y`，右臂为 `-Y`；
- 两基座 X 坐标为 0；
- **左右基座保留各自测得的 Z 高度，不强制假设等高**；
- 两基座中点位于 `base_link` 的 Z 轴，`base_link` 原点位于桌面平面；
- 左右基座旋转保留各自手眼结果中的测量姿态。

profile 当前使用 `installation_model: independent_z`。当左右基座确实不等高时，不能同时要求
“完整三维基座连线严格平行于 Y 轴”和“Y 轴严格平行桌面”；因此这里明确采用前者的桌面平面投影
作为 Y 方向，并独立保留左右 Z 差值。profile 中会记录
`left_base_height_above_table_m`、`right_base_height_above_table_m` 和
`raw_left_right_height_difference_m`，便于检查安装偏差。

`apply_installation_params` 只更新 `dexman_description/config/active_installation_params.xacro`，原始 YAML 和 `.calib` 不会被修改；已有 active 文件会备份为 `.bak`。正式启动和 MoveIt 都只读取这个 active xacro，不会因为某个 `.calib` 文件存在而自动改变姿态。

## Dexman 手眼标定重要注意事项

> **首要排查项：交给 `apriltag_ros` 的图像必须已经矫正。**
> 本次手眼标定出现较大误差时，一个关键问题是把 RealSense 的
> `/camera/camera_top/color/image_raw` 当作已经矫正的图像使用。

当前 `dexman_calibrate` 的默认配置是：

```text
图像：/camera/camera_top/color/image_raw
CameraInfo：/camera/camera_top/color/camera_info
image_is_rectified：false
检测输入：/camera/camera_top/color/image_rect
```

这是一组正确的配置：`image_raw` 带镜头畸变，launch 用 `image_proc` 按同一份 `CameraInfo`
矫正后再交给 `apriltag_ros`。`apriltag_ros` 读取 `P`、忽略 `D`。若相机驱动实际提供了
已经矫正的彩色图像（例如 `image_rect_color`，以实际 `ros2 topic list` 输出为准），才应
改用该图像，并将 `image_is_rectified` 设为 `true`。

**禁止使用以下组合：**

```text
image_raw + image_is_rectified=true
```

修改图像话题时，必须同步修改 `image_is_rectified`，并且手眼标定和 evaluate 必须使用
完全相同的图像、CameraInfo 和 AprilTag 参数。标定前建议确认实际运行参数：

```bash
ros2 topic list | grep camera_top
ros2 topic info /camera/camera_top/color/image_raw
ros2 topic info /camera/camera_top/color/image_rect
ros2 param get /apriltag family
ros2 param get /apriltag size
ros2 param get /apriltag tag.ids
```

如果发现图像话题或 `image_is_rectified` 配置错误，应重启标定 launch 并重新采样、重新计算
手眼标定；已经生成的 `.calib` 不能仅靠修改参数自动修复。应用双臂安装 profile 前，
应先用 `left_arm_evaluate.launch.py` / `right_arm_evaluate.launch.py` 验证结果。

另请注意：左右臂手眼标定时，AprilTag 板必须刚性固定在当前被标定机械臂的末端；把板放在
桌面上只能用于桌面平面标定，不能代替手眼标定。标定 launch 不会启动相机和机器人硬件，
必须确保它们已经发布对应的图像、CameraInfo 和 TF。

双臂安装参数求解默认采用 `installation_model: independent_z`：左右 `base_joint` 的 Z 值分别
来自各自手眼结果，不强制假设左右底座等高。`base_link` 的 Y 方向使用左右基座连线在桌面平面
上的投影；完整三维连线在存在高度差时不会严格平行于 Y 轴。应用 profile 前应检查 YAML 中的
`left_base_height_above_table_m`、`right_base_height_above_table_m` 和
`raw_left_right_height_difference_m`。
