# simple_moveit_control_example

One MoveIt Python motion for the left arm. The pose you fill in is the pose of `left_palm_link` in `left_base_link`.

`LeftArm` is solved at `left_link7`. The palm is a fixed child of that link, so the node converts the palm pose into the matching `left_link7` pose and executes only `left_arm_controller`.

## Fill the pose

Edit `target_palm_pose()` in `simple_moveit_control_example/left_arm_pose.py`. Position is meters. Orientation is a unit quaternion `(x, y, z, w)`. Then set `POSE_READY = True`. The node exits without moving the arm while that flag is false.

The left hand in the model must be DexH13, which is the default. `left_palm_link` is not in the URDF when `left_hand:=none`.

## Run

Start the ROS 2 Control stack first. Do not also run `dexman_control/start.launch.py`.

```bash
# Real robot
ros2 launch dexman_control start_ros2_ctrl.launch.py
ros2 launch simple_moveit_control_example left_arm_pose.launch.py use_sim_time:=false

# Gazebo. Use the same simulation_z_offset as the simulator.
ros2 launch dexman_control start_ros2_sim.launch.py
ros2 launch simple_moveit_control_example left_arm_pose.launch.py \
  use_sim_time:=true simulation_z_offset:=0.77
```

Velocity and acceleration scaling are 0.1. This node plans on its own. It does not need `dexman_moveit_ros2ctrl` `move_group` to be running, and it should not be started while another node is already executing a left-arm trajectory.
