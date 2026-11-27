# AGENTS.md

本仓库 Diana ROS 2 驱动的 agent 说明以 **diana_bringup** 为准：

- 编码约定：[diana_bringup/AGENTS.md](diana_bringup/AGENTS.md)
- 使用说明：[diana_bringup/README.md](diana_bringup/README.md)
- Diana API 实机踩坑与已验证流程：[docs/Diana_API实机使用踩坑记录.md](docs/Diana_API实机使用踩坑记录.md)

修改驱动节点、`diana_msgs` 接口或 `diana_api` 导出时，先读上述文件；涉及力控、伺服、模式切换或实机连接问题时，还要先读 API 实机记录。

## Dexman 标定注意事项

修改或排查 `dexman_calibrate`、AprilTag、顶部相机 TF 或双臂安装标定时，必须优先检查
以下约束：

- 标定板是 AprilTag 36h11、ID 0，黑色方块外边长 0.20 m。检测帧是
  `apriltag_marker_top`。`apriltag_ros` 只用 `CameraInfo.P`，忽略畸变 `D`。
- **图像类型和 `image_is_rectified` 必须匹配。** 当前默认输入是
  `/camera/camera_top/color/image_raw`，因此 `image_is_rectified` 必须为 `false`。
  此时 launch 先用 `image_proc` 发布 `/camera/camera_top/color/image_rect`，再让
  `/apriltag` 订阅这张矫正图。只有使用实际已经矫正的 `image_rect`/`image_rect_color`
  图像时才把 `image_is_rectified` 设置为 `true`，并且不要再矫正一次。
- **禁止把 `image_raw` 与 `image_is_rectified=true` 混用。** 这会让 AprilTag 位姿估计使用
  错误的成像模型，可能造成显著的平移/旋转偏差，并进一步污染 hand-eye 结果。
- 图像和 `CameraInfo` 必须来自同一相机、同一分辨率/内参配置，并且 `camera_info` 必须是
  图像话题的同级话题。修改图像话题后必须同步修改矫正标志，并重新启动矫正节点和
  AprilTag；手眼标定与 evaluate 必须使用相同配置。
- 遇到异常大的手眼误差时，先检查实际运行参数和话题，而不是直接应用安装 profile：
  `ros2 param get /apriltag family`、`ros2 param get /apriltag size`、
  `ros2 param get /apriltag tag.ids`、`ros2 topic info <image_topic>`。
  `image_is_rectified: false` 时 `/apriltag` 的订阅必须是 `image_rect`，不能是 `image_raw`。
- 左右臂 hand-eye 标定时，AprilTag 板必须刚性安装在相应机械臂末端；marker 放在桌面上
  仅用于桌面平面标定，不能代替手眼标定。
- 在 hand-eye 结果经过 evaluator 验证前，不得运行安装参数应用流程或把可疑结果写入
  `active_installation_params.xacro`。
- 修改相机位置后，只重新做独立的顶部相机标定；不要因此自动重算左右机械臂安装参数。
- 双臂安装求解使用 `installation_model: independent_z`：左右 `base_joint` 必须允许使用独立
  的 Z 值，不能因为一次安装测得接近等高就强制共用高度。`base_link` Y 方向定义为左右基座连线
  在桌面平面上的投影方向；左右基座的真实高度差记录在 profile 中并写入 URDF。
- 左右基座不等高时，不能同时满足“完整三维连线严格平行于 base_link Y”和“base_link Y 严格平行
  桌面”。不要重新引入等高约束，也不要把高度差静默当作噪声删除。

本项目曾出现因使用未矫正的 `image_raw` 却把它交给只接受矫正图像的位姿估计而导致标定结果
异常的情况。该项是当前手眼标定问题的首要排查项；修正配置后必须重新采样和重新计算，
旧 `.calib` 文件不会自动修复。完成文档或代码修改后，至少运行 `git diff --check`，并在
实际设备上重新验证图像、CameraInfo、TF 连通性和 evaluator 误差。
