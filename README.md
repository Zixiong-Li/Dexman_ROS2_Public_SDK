# Dexman ROS 2 SDK

ROS 2 Jazzy software for Dexman, a dual-arm Diana 7 cell. The same robot can be driven in two ways. Start only one of them. They both take control of the arms.

- **Direct driver.** `diana_bringup` exposes the vendor Diana API as ROS topics, services, and actions.
- **ROS 2 Control.** `controller_manager` commands the arms and DexH13 hands through hardware interfaces. Gazebo Harmonic uses the same controller configuration.

## Requirements

- Ubuntu 24.04 and ROS 2 Jazzy
- Gazebo Harmonic, only for simulation
- Diana controller SDK, vendored for Linux x86_64 in `diana_api/`
- Serial udev rules for the hands and the SRI force/torque sensors
- Intel RealSense SDK (`librealsense2`) for the top camera

Initialize submodules before the first build. They are `dexh13_hand_ros2`, `realsense-ros`, and `easy_handeye2`.

```bash
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-desktop-full \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros2controlcli ros-jazzy-gz-ros2-control ros-jazzy-ros-gz \
  ros-jazzy-pinocchio ros-jazzy-realtime-tools ros-jazzy-xacro \
  ros-jazzy-moveit ros-jazzy-trac-ik-kinematics-plugin \
  ros-jazzy-joint-state-publisher ros-jazzy-robot-state-publisher
```

## Packages

| Path | Package | Role |
| --- | --- | --- |
| `diana_api/` | `diana_api` | Vendored Diana C/C++ SDK |
| `diana_msgs/` | `diana_msgs` | Messages and services used by the driver |
| `diana_bringup/` | `diana_bringup` | Diana 7 driver node |
| `diana_description/` | `diana_description` | Single-arm URDF |
| `dexman_description/` | `dexman_description` | Dual-arm URDF, hands, force sensors, and table |
| `dexman_control/` | `dexman_control` | Launch files for both control paths |
| `diana_hardware/` | `diana_hardware` | Diana ros2_control hardware, pose, and additional-torque controllers |
| `dexh13_hand_ros2/` | `dexh13_hand` | Paxini DexH13 driver |
| `dexh13_hardware/` | `dexh13_hardware` | DexH13 ros2_control hardware |
| `dexman_gazebo/` | `dexman_gazebo` | Gazebo Harmonic backend |
| `dexman_moveit/` | `dexman_moveit` | MoveIt demo on mock hardware |
| `dexman_moveit_ros2ctrl/` | `dexman_moveit_ros2ctrl` | MoveIt bound to the ros2_control stack |
| `dexman_calibrate/` | `dexman_calibrate` | AprilTag installation and hand-eye calibration |
| `qrby_hand/` | `qrby_hand` | Qingrui Boyuan five-finger hand |
| `sri_ftsensor/` | `sri_ftsensor` | SRI M4313M1A six-axis force/torque sensor |
| `easy_handeye2/` | `easy_handeye2` | Hand-eye calibration UI |
| `realsense-ros/` | `realsense2_camera` | Intel RealSense driver |
| `simple_moveit_control_example/` | `simple_moveit_control_example` | MoveIt Python example: one left-arm pose, TCP `left_palm_link` |

## Build

If conda is on `PATH`, keep the system Python argument below. A full `colcon build` also compiles vendored trees such as `zed-ros2-wrapper`. The command here builds the packages required by the launches in this file.

```bash
colcon build --packages-up-to dexman_control dexman_moveit dexman_moveit_ros2ctrl \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Direct driver

Do not run this section together with `start_ros2_ctrl.launch.py` or `start_ros2_sim.launch.py`.

The cell launch starts both arms, the hand selected by the URDF, both wrist force sensors, the top RealSense, and `robot_state_publisher`. Left IP is `192.168.20.2` and right IP is `192.168.20.3`. Those addresses are fixed in `start.launch.py`. The hand model comes from `dexman_description`: a side is DexH13, QRBY, or neither.

```bash
ros2 launch dexman_control start.launch.py
```

Default serial devices, all overridable:

```bash
ros2 launch dexman_control start.launch.py \
  left_hand_port:=/dev/left_hand \
  right_hand_port:=/dev/right_hand \
  paxini_left_hand_port:=/dev/paxini/LEFT \
  paxini_right_hand_port:=/dev/paxini/RIGHT \
  left_ft_port:=/dev/left_sri \
  right_ft_port:=/dev/right_sri
```

`publish_top_camera_cal` defaults to `false`. Set it to `true` only after a reviewed top-camera calibration should be published.

One arm, without the rest of the cell:

```bash
ros2 launch diana_bringup diana.launch.py \
  robot_id:=left robot_ip:=192.168.20.2
```

The node name is `diana7_left`. With a non-empty `robot_id`, joint names are prefixed (`left_joint1` … `left_joint7`) unless you pass `joint_names` yourself. Clear controller errors and be ready to support the arm before releasing the brake:

```bash
ros2 service call /diana7_left/release_brake std_srvs/srv/Trigger {}
```

MoveIt on mock hardware does not command the real robot:

```bash
ros2 launch dexman_moveit demo.launch.py
```

Topic, service, and action names are in [`diana_bringup/README.md`](diana_bringup/README.md).

## ROS 2 Control

Do not run this section together with `start.launch.py`.

### Real hardware

This launch starts both Diana drivers with `ros2_control_mode:=true`, the selected DexH13 hands, `controller_manager`, `robot_state_publisher`, the wrist force sensors, and the top RealSense. Hardware activation releases the arm brakes, switches the arms to position mode, and enables the hands. It does not home the arms and does not run the hand `initMotorPosition` sequence. Clear device errors and check the workspace before moving.

```bash
ros2 launch dexman_control start_ros2_ctrl.launch.py
```

```bash
ros2 launch dexman_control start_ros2_ctrl.launch.py \
  left_robot_ip:=192.168.20.2 \
  right_robot_ip:=192.168.20.3 \
  left_hand:=dh13 \
  right_hand:=dh13 \
  paxini_left_hand_port:=/dev/paxini/LEFT \
  paxini_right_hand_port:=/dev/paxini/RIGHT \
  left_ft_port:=/dev/left_sri \
  right_ft_port:=/dev/right_sri \
  enable_top_camera:=true \
  enable_ft_sensors:=true
```

`left_hand` and `right_hand` are `dh13` or `none`. QRBY is available only on the direct-driver launch. `publish_top_camera_cal` defaults to `false`.

Active controllers are `joint_state_broadcaster`, `left_arm_controller`, `right_arm_controller`, and one hand trajectory controller for each mounted DexH13. Pose and additional-torque controllers are loaded inactive. Switch a whole arm at a time:

```bash
ros2 control switch_controllers --strict --switch-timeout 15 \
  --deactivate left_arm_controller --activate left_pose_controller
```

The arm `effort` interface is the vendor additional torque (`sendTorque_rt`). The controller already applies its own compensation. Do not add another gravity term on the real robot.

### Gazebo

```bash
ros2 launch dexman_control start_ros2_sim.launch.py
ros2 launch dexman_control start_ros2_sim.launch.py gui:=false
```

The simulated `world` → `base_link` offset is `0.77` m along +Z (`simulation_z_offset`). Real hardware stays at 0. Simulation publishes `/clock`; clients must use sim time. `paused:=true` waits until Gazebo is resumed before controller activation finishes.

### MoveIt on ROS 2 Control

One shot for Gazebo, controllers, MoveIt, and RViz. Do not also start `start_ros2_sim.launch.py`:

```bash
ros2 launch dexman_moveit_ros2ctrl demo.launch.py
```

Attach MoveIt to a stack that is already running. Pass the same `simulation_z_offset` to both launches when you change it.

```bash
ros2 launch dexman_control start_ros2_sim.launch.py
ros2 launch dexman_moveit_ros2ctrl moveit.launch.py use_sim_time:=true
```

```bash
ros2 launch dexman_control start_ros2_ctrl.launch.py
ros2 launch dexman_moveit_ros2ctrl moveit.launch.py use_sim_time:=false
```

`use_rviz:=false` skips RViz. Execute MoveIt trajectories with the arm joint-trajectory controllers active. Kinematics use TRAC-IK.

### Left-arm pose example

`simple_moveit_control_example` plans with MoveIt Python and executes on `left_arm_controller`. Fill in the pose of `left_palm_link` in `left_base_link` before running it. The node does not move the arm until that placeholder is replaced. Start the ROS 2 Control stack first, with the left hand as DexH13.

```bash
ros2 launch simple_moveit_control_example left_arm_pose.launch.py use_sim_time:=false
```

For Gazebo, pass `use_sim_time:=true` and the same `simulation_z_offset` as the simulator. Details are in [`simple_moveit_control_example/README.md`](simple_moveit_control_example/README.md).

Controller names, pose streaming, and torque streaming are documented in [`docs/ROS2_Control与仿真.md`](docs/ROS2_Control与仿真.md).

## Notes

- `diana_description` is not an official inertial model. Mass and inertia can be wrong. Use force and torque modes with care.
- Hands and the SRI sensors are serial devices. Setup is in [`qrby_hand/README.md`](qrby_hand/README.md), [`dexh13_hand_ros2/README.md`](dexh13_hand_ros2/README.md), and [`sri_ftsensor/README.md`](sri_ftsensor/README.md).
- The industrial Diana API has no absolute joint-torque mode and cannot turn off its internal gravity compensation.

## Further reading

- Driver API: [`diana_bringup/README.md`](diana_bringup/README.md)
- Base installation pose: [`docs/安装姿态.md`](docs/安装姿态.md)
- Calibration: [`dexman_calibrate/README.md`](dexman_calibrate/README.md)
- ROS 2 Control and Gazebo: [`docs/ROS2_Control与仿真.md`](docs/ROS2_Control与仿真.md)

## Related projects

- FCI library for Diana 7: <https://github.com/kiramint/libfranka-diana7>
- FCI-based `diana_ros2`: <https://github.com/AgileRobots-APAC/diana_ros2/>
