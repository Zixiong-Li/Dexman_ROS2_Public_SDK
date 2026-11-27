#include "diana_bringup/diana_node.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace diana_bringup
{
namespace
{

constexpr std::array<double, 3> kLeftInstallRpy{
  -1.04919817121, -0.698280688524, -0.372433749971};
constexpr std::array<double, 3> kLeftInstallXyz{0.0, 0.10226963534, 0.421108247415};
constexpr std::array<double, 3> kRightInstallRpy{
  1.05214067504, -0.692711003581, 0.362864230278};
constexpr std::array<double, 3> kRightInstallXyz{0.0, -0.10226963534, 0.423400099967};

bool readActiveInstallPose(
  const std::string & side,
  std::array<double, 3> & xyz,
  std::array<double, 3> & rpy,
  std::string & path_out,
  std::string & error)
{
  std::string share;
  try {
    share = ament_index_cpp::get_package_share_directory("dexman_description");
  } catch (const std::exception & ex) {
    error = ex.what();
    return false;
  }
  path_out = share + "/config/active_installation_params.xacro";
  std::ifstream input(path_out);
  if (!input) {
    error = "cannot open " + path_out;
    return false;
  }

  const std::string prefix = "dexman_active_" + side + "_base_";
  std::map<std::string, double> values;
  std::string line;
  while (std::getline(input, line)) {
    const auto name_pos = line.find("name=\"");
    const auto value_pos = line.find("value=\"");
    if (name_pos == std::string::npos || value_pos == std::string::npos) {
      continue;
    }
    const auto name_end = line.find('"', name_pos + 6);
    const auto value_end = line.find('"', value_pos + 7);
    if (name_end == std::string::npos || value_end == std::string::npos) {
      continue;
    }
    const std::string name = line.substr(name_pos + 6, name_end - (name_pos + 6));
    if (name.compare(0, prefix.size(), prefix) != 0) {
      continue;
    }
    const std::string field = name.substr(prefix.size());
    if (field != "x" && field != "y" && field != "z" &&
      field != "roll" && field != "pitch" && field != "yaw")
    {
      continue;
    }
    try {
      values[field] = std::stod(line.substr(value_pos + 7, value_end - (value_pos + 7)));
    } catch (const std::exception &) {
      error = "bad value for " + name + " in " + path_out;
      return false;
    }
  }

  for (const char * field : {"x", "y", "z", "roll", "pitch", "yaw"}) {
    if (values.find(field) == values.end()) {
      error = "missing " + prefix + field + " in " + path_out;
      return false;
    }
  }
  xyz = {values["x"], values["y"], values["z"]};
  rpy = {values["roll"], values["pitch"], values["yaw"]};
  return true;
}

double durationToSec(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1e-9;
}

std::array<double, kJointCount> lerp(
  const std::array<double, kJointCount> & a, const std::array<double, kJointCount> & b, double alpha)
{
  std::array<double, kJointCount> out{};
  const double t = std::clamp(alpha, 0.0, 1.0);
  for (int i = 0; i < kJointCount; ++i) {
    out[i] = a[i] + (b[i] - a[i]) * t;
  }
  return out;
}

bool parseControlMode(const std::string & name, int8_t mode, mode_e & out, std::string & error)
{
  std::string key = name;
  std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (!key.empty()) {
    if (key == "position" || key == "t_mode_position") {
      out = T_MODE_POSITION;
      return true;
    }
    if (key == "joint_impedance" || key == "t_mode_joint_impedance") {
      out = T_MODE_JOINT_IMPEDANCE;
      return true;
    }
    if (key == "cart_impedance" || key == "cartesian_impedance" || key == "t_mode_cart_impedance") {
      out = T_MODE_CART_IMPEDANCE;
      return true;
    }
    error = "unknown control mode_name '" + name + "'";
    return false;
  }
  switch (mode) {
    case 0:
      out = T_MODE_POSITION;
      return true;
    case 1:
      out = T_MODE_JOINT_IMPEDANCE;
      return true;
    case 2:
      out = T_MODE_CART_IMPEDANCE;
      return true;
    default:
      error = "unknown control mode " + std::to_string(mode);
      return false;
  }
}

std::string toLower(std::string key)
{
  std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return key;
}

bool parseFrameType(const std::string & name, int32_t frame_type, int & out, std::string & error)
{
  const std::string key = toLower(name);
  if (!key.empty()) {
    if (key == "base" || key == "world") {
      out = 0;
      return true;
    }
    if (key == "tool" || key == "tcp") {
      out = 1;
      return true;
    }
    if (key == "custom") {
      error = "custom force frame is not supported";
      return false;
    }
    error = "unknown frame_type_name '" + name + "'";
    return false;
  }
  if (frame_type == 0 || frame_type == 1) {
    out = frame_type;
    return true;
  }
  if (frame_type == 2) {
    error = "custom force frame is not supported";
    return false;
  }
  error = "unknown frame_type " + std::to_string(frame_type);
  return false;
}

bool parseTcpDirection(const std::string & name, int8_t direction, tcp_direction_e & out, std::string & error)
{
  const std::string key = toLower(name);
  if (!key.empty()) {
    if (key == "x_up" || key == "t_move_x_up") {
      out = T_MOVE_X_UP;
      return true;
    }
    if (key == "x_down" || key == "t_move_x_down") {
      out = T_MOVE_X_DOWN;
      return true;
    }
    if (key == "y_up" || key == "t_move_y_up") {
      out = T_MOVE_Y_UP;
      return true;
    }
    if (key == "y_down" || key == "t_move_y_down") {
      out = T_MOVE_Y_DOWN;
      return true;
    }
    if (key == "z_up" || key == "t_move_z_up") {
      out = T_MOVE_Z_UP;
      return true;
    }
    if (key == "z_down" || key == "t_move_z_down") {
      out = T_MOVE_Z_DOWN;
      return true;
    }
    error = "unknown TCP direction_name '" + name + "'";
    return false;
  }
  switch (direction) {
    case 0:
      out = T_MOVE_X_UP;
      return true;
    case 1:
      out = T_MOVE_X_DOWN;
      return true;
    case 2:
      out = T_MOVE_Y_UP;
      return true;
    case 3:
      out = T_MOVE_Y_DOWN;
      return true;
    case 4:
      out = T_MOVE_Z_UP;
      return true;
    case 5:
      out = T_MOVE_Z_DOWN;
      return true;
    default:
      error = "unknown TCP direction " + std::to_string(direction);
      return false;
  }
}

bool parseJointDirection(
  const std::string & name, int8_t direction, joint_direction_e & out, std::string & error)
{
  const std::string key = toLower(name);
  if (!key.empty()) {
    if (key == "up" || key == "t_move_up" || key == "positive") {
      out = T_MOVE_UP;
      return true;
    }
    if (key == "down" || key == "t_move_down" || key == "negative") {
      out = T_MOVE_DOWN;
      return true;
    }
    error = "unknown joint direction_name '" + name + "'";
    return false;
  }
  switch (direction) {
    case 0:
      out = T_MOVE_UP;
      return true;
    case 1:
      out = T_MOVE_DOWN;
      return true;
    default:
      error = "unknown joint direction " + std::to_string(direction);
      return false;
  }
}

}  // namespace

DianaNode::DianaNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("diana7", options)
{
  declareParameters();
  if (ros2_control_mode_ && (admittance_enable_ || cartesian_enable_)) {
    throw std::invalid_argument("ros2_control_mode excludes local admittance and Cartesian impedance loops");
  }

  joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
    "~/joint_states", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
  cartesian_state_pub_ = create_publisher<diana_msgs::msg::CartesianImpedanceState>(
    "~/cartesian_impedance_state", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
  servo_j_sub_ = create_subscription<diana_msgs::msg::ServoJ>(
    ros2_control_mode_ ? "~/ros2_control/servo_j" : "~/servo_j", rclcpp::QoS(1), std::bind(&DianaNode::onServoJ, this, std::placeholders::_1));
  servo_l_sub_ = create_subscription<diana_msgs::msg::ServoL>(
    "~/servo_l", rclcpp::QoS(1), std::bind(&DianaNode::onServoL, this, std::placeholders::_1));
  cartesian_target_sub_ = create_subscription<diana_msgs::msg::ServoL>(
    "~/cartesian_impedance_target", rclcpp::QoS(1),
    std::bind(&DianaNode::onCartesianImpedanceTarget, this, std::placeholders::_1));
  start_cartesian_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/start_cartesian_impedance",
    std::bind(&DianaNode::onStartCartesianImpedance, this, std::placeholders::_1, std::placeholders::_2));
  stop_cartesian_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/stop_cartesian_impedance",
    std::bind(&DianaNode::onStopCartesianImpedance, this, std::placeholders::_1, std::placeholders::_2));
  set_cartesian_srv_ = create_service<diana_msgs::srv::SetCartesianImpedance>(
    "~/set_cartesian_impedance",
    std::bind(&DianaNode::onSetCartesianImpedance, this, std::placeholders::_1, std::placeholders::_2));

  release_brake_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/release_brake",
    std::bind(&DianaNode::onReleaseBrake, this, std::placeholders::_1, std::placeholders::_2));
  hold_brake_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/hold_brake", std::bind(&DianaNode::onHoldBrake, this, std::placeholders::_1, std::placeholders::_2));
  clean_error_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/clean_error", std::bind(&DianaNode::onCleanError, this, std::placeholders::_1, std::placeholders::_2));
  resume_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/resume", std::bind(&DianaNode::onResume, this, std::placeholders::_1, std::placeholders::_2));
  stop_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/stop", std::bind(&DianaNode::onStop, this, std::placeholders::_1, std::placeholders::_2));
  set_control_mode_srv_ = create_service<diana_msgs::srv::SetControlMode>(
    ros2_control_mode_ ? "~/ros2_control/set_control_mode" : "~/set_control_mode",
    std::bind(&DianaNode::onSetControlMode, this, std::placeholders::_1, std::placeholders::_2));
  move_j_srv_ = create_service<diana_msgs::srv::MoveJ>(
    "~/move_j", std::bind(&DianaNode::onMoveJ, this, std::placeholders::_1, std::placeholders::_2));
  move_l_srv_ = create_service<diana_msgs::srv::MoveL>(
    "~/move_l", std::bind(&DianaNode::onMoveL, this, std::placeholders::_1, std::placeholders::_2));
  move_j_to_pose_srv_ = create_service<diana_msgs::srv::MoveJToPose>(
    "~/move_j_to_pose",
    std::bind(&DianaNode::onMoveJToPose, this, std::placeholders::_1, std::placeholders::_2));
  move_l_to_target_srv_ = create_service<diana_msgs::srv::MoveLToTarget>(
    "~/move_l_to_target",
    std::bind(&DianaNode::onMoveLToTarget, this, std::placeholders::_1, std::placeholders::_2));
  move_j_to_target_srv_ = create_service<diana_msgs::srv::MoveJ>(
    "~/move_j_to_target", std::bind(&DianaNode::onMoveJ, this, std::placeholders::_1, std::placeholders::_2));
  move_l_to_pose_srv_ = create_service<diana_msgs::srv::MoveL>(
    "~/move_l_to_pose", std::bind(&DianaNode::onMoveL, this, std::placeholders::_1, std::placeholders::_2));
  move_tcp_srv_ = create_service<diana_msgs::srv::MoveTcp>(
    "~/move_tcp", std::bind(&DianaNode::onMoveTcp, this, std::placeholders::_1, std::placeholders::_2));
  rotation_tcp_srv_ = create_service<diana_msgs::srv::RotationTcp>(
    "~/rotation_tcp", std::bind(&DianaNode::onRotationTcp, this, std::placeholders::_1, std::placeholders::_2));
  move_joint_srv_ = create_service<diana_msgs::srv::MoveJoint>(
    "~/move_joint", std::bind(&DianaNode::onMoveJoint, this, std::placeholders::_1, std::placeholders::_2));
  move_l_to_pose_ex_srv_ = create_service<diana_msgs::srv::MoveLToPoseEx>(
    "~/move_l_to_pose_ex",
    std::bind(&DianaNode::onMoveLToPoseEx, this, std::placeholders::_1, std::placeholders::_2));
  power_on_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/power_on", std::bind(&DianaNode::onPowerOn, this, std::placeholders::_1, std::placeholders::_2));
  power_on_confirmation_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/power_on_confirmation",
    std::bind(&DianaNode::onPowerOnConfirmation, this, std::placeholders::_1, std::placeholders::_2));
  power_off_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/power_off", std::bind(&DianaNode::onPowerOff, this, std::placeholders::_1, std::placeholders::_2));
  set_avoid_singular_srv_ = create_service<std_srvs::srv::SetBool>(
    "~/set_avoid_singular",
    std::bind(&DianaNode::onSetAvoidSingular, this, std::placeholders::_1, std::placeholders::_2));
  get_avoid_singular_srv_ = create_service<diana_msgs::srv::GetAvoidSingular>(
    "~/get_avoid_singular",
    std::bind(&DianaNode::onGetAvoidSingular, this, std::placeholders::_1, std::placeholders::_2));
  set_safety_speed_limit_srv_ = create_service<diana_msgs::srv::SetSafetySpeedLimit>(
    "~/set_safety_speed_limit",
    std::bind(&DianaNode::onSetSafetySpeedLimit, this, std::placeholders::_1, std::placeholders::_2));
  get_safety_speed_limit_srv_ = create_service<diana_msgs::srv::GetSafetySpeedLimit>(
    "~/get_safety_speed_limit",
    std::bind(&DianaNode::onGetSafetySpeedLimit, this, std::placeholders::_1, std::placeholders::_2));
  get_tcp_quaternion_srv_ = create_service<diana_msgs::srv::GetTcpQuaternion>(
    "~/get_tcp_quaternion",
    std::bind(&DianaNode::onGetTcpQuaternion, this, std::placeholders::_1, std::placeholders::_2));
  add_tcp_pose_srv_ = create_service<diana_msgs::srv::TcpPoseByName>(
    "~/add_tcp_pose",
    std::bind(&DianaNode::onAddTcpPose, this, std::placeholders::_1, std::placeholders::_2));
  set_tcp_pose_by_name_srv_ = create_service<diana_msgs::srv::TcpPoseByName>(
    "~/set_tcp_pose_by_name",
    std::bind(&DianaNode::onSetTcpPoseByName, this, std::placeholders::_1, std::placeholders::_2));
  delete_tcp_pose_by_name_srv_ = create_service<diana_msgs::srv::TcpName>(
    "~/delete_tcp_pose_by_name",
    std::bind(&DianaNode::onDeleteTcpPoseByName, this, std::placeholders::_1, std::placeholders::_2));
  switch_tcp_pose_by_name_srv_ = create_service<diana_msgs::srv::TcpName>(
    "~/switch_tcp_pose_by_name",
    std::bind(&DianaNode::onSwitchTcpPoseByName, this, std::placeholders::_1, std::placeholders::_2));
  set_arm_type_srv_ = create_service<diana_msgs::srv::SetArmType>(
    "~/set_arm_type",
    std::bind(&DianaNode::onSetArmType, this, std::placeholders::_1, std::placeholders::_2));
  get_arm_type_srv_ = create_service<diana_msgs::srv::GetArmType>(
    "~/get_arm_type",
    std::bind(&DianaNode::onGetArmType, this, std::placeholders::_1, std::placeholders::_2));
  pause_task_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/pause_task", std::bind(&DianaNode::onPauseTask, this, std::placeholders::_1, std::placeholders::_2));
  get_pause_position_srv_ = create_service<diana_msgs::srv::GetPausePosition>(
    "~/get_pause_position",
    std::bind(&DianaNode::onGetPausePosition, this, std::placeholders::_1, std::placeholders::_2));
  move_j_to_target_when_pause_srv_ = create_service<diana_msgs::srv::PauseMoveJoints>(
    "~/move_j_to_target_when_pause",
    std::bind(&DianaNode::onMoveJToTargetWhenPause, this, std::placeholders::_1, std::placeholders::_2));
  move_j_to_pose_when_pause_srv_ = create_service<diana_msgs::srv::PauseMovePose>(
    "~/move_j_to_pose_when_pause",
    std::bind(&DianaNode::onMoveJToPoseWhenPause, this, std::placeholders::_1, std::placeholders::_2));
  move_l_to_target_when_pause_srv_ = create_service<diana_msgs::srv::PauseMoveJoints>(
    "~/move_l_to_target_when_pause",
    std::bind(&DianaNode::onMoveLToTargetWhenPause, this, std::placeholders::_1, std::placeholders::_2));
  move_l_to_pose_when_pause_srv_ = create_service<diana_msgs::srv::PauseMovePose>(
    "~/move_l_to_pose_when_pause",
    std::bind(&DianaNode::onMoveLToPoseWhenPause, this, std::placeholders::_1, std::placeholders::_2));

  is_collision_srv_ = create_service<diana_msgs::srv::IsCollision>(
    "~/is_collision", std::bind(&DianaNode::onIsCollision, this, std::placeholders::_1, std::placeholders::_2));
  enable_collision_detection_srv_ = create_service<std_srvs::srv::SetBool>(
    "~/enable_collision_detection",
    std::bind(&DianaNode::onEnableCollisionDetection, this, std::placeholders::_1, std::placeholders::_2));
  set_joint_collision_srv_ = create_service<diana_msgs::srv::SetJointCollision>(
    "~/set_joint_collision",
    std::bind(&DianaNode::onSetJointCollision, this, std::placeholders::_1, std::placeholders::_2));
  set_cart_collision_srv_ = create_service<diana_msgs::srv::SetCartCollision>(
    "~/set_cart_collision",
    std::bind(&DianaNode::onSetCartCollision, this, std::placeholders::_1, std::placeholders::_2));
  set_resultant_collision_srv_ = create_service<diana_msgs::srv::SetResultantCollision>(
    "~/set_resultant_collision",
    std::bind(&DianaNode::onSetResultantCollision, this, std::placeholders::_1, std::placeholders::_2));
  set_collision_level_srv_ = create_service<diana_msgs::srv::SetCollisionLevel>(
    "~/set_collision_level",
    std::bind(&DianaNode::onSetCollisionLevel, this, std::placeholders::_1, std::placeholders::_2));

  set_joint_impeda_srv_ = create_service<diana_msgs::srv::SetJointImpeda>(
    "~/set_joint_impeda",
    std::bind(&DianaNode::onSetJointImpeda, this, std::placeholders::_1, std::placeholders::_2));
  get_joint_impeda_srv_ = create_service<diana_msgs::srv::GetJointImpeda>(
    "~/get_joint_impeda",
    std::bind(&DianaNode::onGetJointImpeda, this, std::placeholders::_1, std::placeholders::_2));
  set_cart_impeda_srv_ = create_service<diana_msgs::srv::SetCartImpeda>(
    "~/set_cart_impeda",
    std::bind(&DianaNode::onSetCartImpeda, this, std::placeholders::_1, std::placeholders::_2));
  get_cart_impeda_srv_ = create_service<diana_msgs::srv::GetCartImpeda>(
    "~/get_cart_impeda",
    std::bind(&DianaNode::onGetCartImpeda, this, std::placeholders::_1, std::placeholders::_2));
  set_cart_impedance_coordinate_type_srv_ = create_service<diana_msgs::srv::SetCartImpedanceCoordinateType>(
    "~/set_cart_impedance_coordinate_type",
    std::bind(&DianaNode::onSetCartImpedanceCoordinateType, this, std::placeholders::_1, std::placeholders::_2));
  get_cart_impedance_coordinate_type_srv_ = create_service<diana_msgs::srv::GetCartImpedanceCoordinateType>(
    "~/get_cart_impedance_coordinate_type",
    std::bind(&DianaNode::onGetCartImpedanceCoordinateType, this, std::placeholders::_1, std::placeholders::_2));
  set_joint_locked_in_cart_impedance_mode_srv_ = create_service<diana_msgs::srv::SetJointLockedInCartImpedanceMode>(
    "~/set_joint_locked_in_cart_impedance_mode",
    std::bind(&DianaNode::onSetJointLockedInCartImpedanceMode, this, std::placeholders::_1, std::placeholders::_2));
  get_joint_locked_in_cart_impedance_mode_srv_ = create_service<diana_msgs::srv::GetJointLockedInCartImpedanceMode>(
    "~/get_joint_locked_in_cart_impedance_mode",
    std::bind(&DianaNode::onGetJointLockedInCartImpedanceMode, this, std::placeholders::_1, std::placeholders::_2));

  enter_force_mode_srv_ = create_service<diana_msgs::srv::EnterForceMode>(
    "~/enter_force_mode",
    std::bind(&DianaNode::onEnterForceMode, this, std::placeholders::_1, std::placeholders::_2));
  leave_force_mode_srv_ = create_service<diana_msgs::srv::LeaveForceMode>(
    "~/leave_force_mode",
    std::bind(&DianaNode::onLeaveForceMode, this, std::placeholders::_1, std::placeholders::_2));
  update_force_srv_ = create_service<diana_msgs::srv::UpdateForce>(
    "~/update_force",
    std::bind(&DianaNode::onUpdateForce, this, std::placeholders::_1, std::placeholders::_2));
  wait_move_srv_ = create_service<diana_msgs::srv::WaitMove>(
    "~/wait_move",
    std::bind(&DianaNode::onWaitMove, this, std::placeholders::_1, std::placeholders::_2));
  enable_torque_receiver_srv_ = create_service<std_srvs::srv::SetBool>(
    ros2_control_mode_ ? "~/ros2_control/enable_torque_receiver" : "~/enable_torque_receiver",
    std::bind(&DianaNode::onEnableTorqueReceiver, this, std::placeholders::_1, std::placeholders::_2));
  send_torque_rt_srv_ = create_service<diana_msgs::srv::SendTorqueRt>(
    "~/send_torque_rt",
    std::bind(&DianaNode::onSendTorqueRt, this, std::placeholders::_1, std::placeholders::_2));

  forward_srv_ = create_service<diana_msgs::srv::ForwardKinematics>(
    "~/forward", std::bind(&DianaNode::onForward, this, std::placeholders::_1, std::placeholders::_2));
  inverse_srv_ = create_service<diana_msgs::srv::InverseKinematics>(
    "~/inverse", std::bind(&DianaNode::onInverse, this, std::placeholders::_1, std::placeholders::_2));
  inverse_ext_srv_ = create_service<diana_msgs::srv::InverseExt>(
    "~/inverse_ext", std::bind(&DianaNode::onInverseExt, this, std::placeholders::_1, std::placeholders::_2));

  fjt_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    this,
    "~/follow_joint_trajectory",
    std::bind(&DianaNode::handleFjtGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&DianaNode::handleFjtCancel, this, std::placeholders::_1),
    std::bind(&DianaNode::handleFjtAccepted, this, std::placeholders::_1));
  get_robot_snapshot_srv_ = create_service<diana_msgs::srv::GetRobotSnapshot>(
    "~/get_robot_snapshot",
    std::bind(&DianaNode::onGetRobotSnapshot, this, std::placeholders::_1, std::placeholders::_2));
  identification_server_ = rclcpp_action::create_server<RunIdentificationTrajectory>(
    this,
    "~/run_identification_trajectory",
    std::bind(&DianaNode::handleIdentificationGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&DianaNode::handleIdentificationCancel, this, std::placeholders::_1),
    std::bind(&DianaNode::handleIdentificationAccepted, this, std::placeholders::_1));

  dynamics_capture_runner_ = std::make_unique<DynamicsCaptureRunner>(sdk_, dynamics_recorder_);
  if (ros2_control_mode_) {
    servo_l_sub_.reset(); cartesian_target_sub_.reset();
    fjt_server_.reset(); identification_server_.reset(); send_torque_rt_srv_.reset();
    enter_force_mode_srv_.reset(); leave_force_mode_srv_.reset(); update_force_srv_.reset(); resume_srv_.reset();
    bridge_torque_sub_ = create_subscription<diana_msgs::msg::TorqueCommand>(
      "~/ros2_control/torque", rclcpp::QoS(1),
      [this](diana_msgs::msg::TorqueCommand::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(bridge_mutex_);
        if (!bridge_enabled_ || !torque_receiver_user_) return;
        const double age = (now() - rclcpp::Time(msg->header.stamp)).seconds();
        if (!std::isfinite(age) || age < -0.05 || age > 0.2 ||
            !std::isfinite(msg->duration) || msg->duration <= 0 || msg->duration > 0.1 ||
            !std::all_of(msg->torque.begin(), msg->torque.end(), [](double v) { return std::isfinite(v); })) return;
        const auto result = sdk_.sendTorqueRt(msg->torque.data(), msg->duration);
        if (result.ok) { bridge_last_command_ = std::chrono::steady_clock::now(); bridge_seen_command_ = true; }
        // A busy SDK skips one sample; the watchdog still bounds the last successful command.
      });
    bridge_watchdog_ = create_wall_timer(std::chrono::milliseconds(10), [this] {
      std::lock_guard<std::mutex> lock(bridge_mutex_);
      if (!bridge_enabled_ || !bridge_seen_command_ || std::chrono::duration<double>(
          std::chrono::steady_clock::now() - bridge_last_command_).count() <= 0.2) return;
      bridge_enabled_ = false;
      if (torque_receiver_user_) {
        std::array<double, kJointCount> zero{};
        sdk_.sendTorqueRtWait(zero.data(), 0.01);
      }
      stopForceAndTorque(); sdk_.stop();
      RCLCPP_ERROR(get_logger(), "ros2_control command timeout; stopped, explicit mode transition required");
    });
  }


  publish_thread_ = std::thread(&DianaNode::publishLoop, this);
  sdk_.setStateHandler([this](const RobotSnapshot & snap) {
    enqueueJointStates(snap);
    dynamics_recorder_.push(snap);
  });

  if (admittance_enable_) {
    std::string error;
    if (!admittance_.load(admittance_config_, error)) {
      RCLCPP_ERROR(get_logger(), "Admittance model failed to load: %s", error.c_str());
      admittance_enable_ = false;
    } else {
      const auto g = admittance_.gravityInBase();
      RCLCPP_INFO(
        get_logger(),
        "Admittance loaded (cycle %d Hz, torque_scale %.3f, g_base [%.4f %.4f %.4f]). "
        "Call release_brake to start the 1 kHz loop.",
        admittance_config_.cycle_hz, admittance_config_.torque_scale, g[0], g[1], g[2]);
    }
  }

  if (cartesian_enable_ && admittance_enable_) {
    RCLCPP_ERROR(
      get_logger(),
      "cartesian_impedance.enable and admittance.enable cannot both be true; "
      "cartesian impedance was not loaded");
    cartesian_enable_ = false;
  }
  if (cartesian_enable_) {
    if (cartesian_config_.urdf_xml.empty()) {
      cartesian_config_.urdf_xml = admittance_config_.urdf_xml;
    }
    std::string error;
    if (!cartesian_.load(cartesian_config_, error)) {
      RCLCPP_ERROR(get_logger(), "Cartesian impedance model failed to load: %s", error.c_str());
      cartesian_enable_ = false;
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Cartesian impedance loaded (cycle %d Hz). release_brake does not start it; "
        "call ~/start_cartesian_impedance.",
        cartesian_config_.cycle_hz);
    }
  }

  if (!connectIfRequested()) {
    RCLCPP_WARN(get_logger(), "Diana node is up but not connected to a robot");
  }
}

DianaNode::~DianaNode()
{
  cancel_identification_ = true;
  if (sdk_.connected()) {
    sdk_.stop();
  }
  {
    std::lock_guard<std::mutex> lock(identification_thread_mutex_);
    if (identification_thread_.joinable()) {
      identification_thread_.join();
    }
  }
  dynamics_recorder_.stop();
  sdk_.setStateHandler(nullptr);
  stopCartesianImpedance();
  stopAdmittance();
  stopForceAndTorque();
  {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    shutting_down_ = true;
  }
  publish_cv_.notify_all();
  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
  if (sdk_.connected()) {
    sdk_.stop();
    sdk_.disconnect();
  }
}

void DianaNode::declareParameters()
{
  ros2_control_mode_ = declare_parameter<bool>("ros2_control_mode", false);
  robot_id_ = declare_parameter<std::string>("robot_id", "");
  robot_ip_ = declare_parameter<std::string>("robot_ip", "192.168.20.2");
  declare_parameter<bool>("connect_on_start", true);
  declare_parameter<int>("push_period_ms", 10);
  joint_names_ = declare_parameter<std::vector<std::string>>(
    "joint_names",
    std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"});
  servo_time_ = declare_parameter<double>("servo.time", 0.01);
  servo_lookahead_ = declare_parameter<double>("servo.lookahead_time", 0.1);
  servo_gain_ = declare_parameter<double>("servo.gain", 300.0);
  servo_scale_ = declare_parameter<double>("servo.scale", 1.0);
  servo_min_interval_ = declare_parameter<double>("servo.min_interval", 0.005);
  servo_reliable_ = declare_parameter<bool>("servo.reliable", false);
  goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.01);
  admittance_enable_ = declare_parameter<bool>("admittance.enable", false);
  cartesian_enable_ = declare_parameter<bool>("cartesian_impedance.enable", false);
  cartesian_config_.urdf_xml = declare_parameter<std::string>("cartesian_impedance.urdf_xml", "");
  cartesian_config_.send_duration_s = declare_parameter<double>("cartesian_impedance.send_duration", 0.002);
  cartesian_config_.velocity_limit = declare_parameter<double>("cartesian_impedance.velocity_limit", 3.0);
  cartesian_config_.cycle_hz = static_cast<int>(declare_parameter<int>("cartesian_impedance.cycle_hz", 1000));
  cartesian_config_.rt_priority = static_cast<int>(declare_parameter<int>("cartesian_impedance.rt_priority", 80));
  cartesian_config_.max_linear_error = declare_parameter<double>(
    "cartesian_impedance.max_linear_error", kCartesianMaxLinearError);
  cartesian_config_.max_angular_error = declare_parameter<double>(
    "cartesian_impedance.max_angular_error", kCartesianMaxAngularError);
  admittance_config_.urdf_xml = declare_parameter<std::string>("admittance.urdf_xml", "");
  admittance_config_.torque_scale = declare_parameter<double>("admittance.torque_scale", 0.0);
  admittance_config_.send_duration_s = declare_parameter<double>("admittance.send_duration", 0.002);
  admittance_config_.velocity_limit = declare_parameter<double>("admittance.velocity_limit", 3.0);
  admittance_config_.cycle_hz = static_cast<int>(declare_parameter<int>("admittance.cycle_hz", 1000));
  admittance_config_.rt_priority = static_cast<int>(declare_parameter<int>("admittance.rt_priority", 80));
  const bool right_arm = robot_id_ == "right";
  const auto & fallback_rpy = right_arm ? kRightInstallRpy : kLeftInstallRpy;
  const auto & fallback_xyz = right_arm ? kRightInstallXyz : kLeftInstallXyz;
  const std::string install_side = right_arm ? "right" : "left";
  const auto install_rpy = declare_parameter<std::vector<double>>(
    "admittance.install_rpy", std::vector<double>(fallback_rpy.begin(), fallback_rpy.end()));
  const auto install_xyz = declare_parameter<std::vector<double>>(
    "admittance.install_xyz", std::vector<double>(fallback_xyz.begin(), fallback_xyz.end()));
  const auto damping = declare_parameter<std::vector<double>>(
    "admittance.damping", std::vector<double>{2.0, 2.0, 1.0, 1.0, 0.5, 0.5, 0.5});
  (void)install_xyz;

  std::string error;
  if (!fillFixedArray(install_rpy, admittance_config_.install_rpy.data(), 3, "admittance.install_rpy", error)) {
    RCLCPP_WARN(get_logger(), "%s; using %s-arm defaults", error.c_str(), install_side.c_str());
    admittance_config_.install_rpy = fallback_rpy;
  }
  std::array<double, 3> file_xyz{};
  std::array<double, 3> file_rpy{};
  std::string install_path;
  std::string install_error;
  if (readActiveInstallPose(install_side, file_xyz, file_rpy, install_path, install_error)) {
    admittance_config_.install_rpy = file_rpy;
    set_parameters({
      rclcpp::Parameter(
        "admittance.install_rpy", std::vector<double>(file_rpy.begin(), file_rpy.end())),
      rclcpp::Parameter(
        "admittance.install_xyz", std::vector<double>(file_xyz.begin(), file_xyz.end())),
    });
    RCLCPP_INFO(
      get_logger(), "Install pose for dynamics identification from %s rpy [%.6f %.6f %.6f]",
      install_path.c_str(), file_rpy[0], file_rpy[1], file_rpy[2]);
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Active installation file unavailable (%s); identification uses admittance.install_rpy",
      install_error.c_str());
  }
  if (!fillFixedArray(damping, admittance_config_.damping.data(), kJointCount, "admittance.damping", error)) {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    admittance_config_.damping = {2.0, 2.0, 1.0, 1.0, 0.5, 0.5, 0.5};
  }
  const auto cartesian_stiffness = declare_parameter<std::vector<double>>(
    "cartesian_impedance.stiffness",
    std::vector<double>(kCartesianStiffness.begin(), kCartesianStiffness.end()));
  const auto cartesian_damping = declare_parameter<std::vector<double>>(
    "cartesian_impedance.damping",
    std::vector<double>(kCartesianDamping.begin(), kCartesianDamping.end()));
  const auto cartesian_null_damping = declare_parameter<std::vector<double>>(
    "cartesian_impedance.nullspace_damping",
    std::vector<double>(kCartesianNullDamping.begin(), kCartesianNullDamping.end()));
  const auto cartesian_null_stiffness = declare_parameter<std::vector<double>>(
    "cartesian_impedance.nullspace_stiffness", std::vector<double>(kJointCount, 0.0));
  const auto cartesian_max_force = declare_parameter<std::vector<double>>(
    "cartesian_impedance.max_force",
    std::vector<double>(kCartesianMaxForce.begin(), kCartesianMaxForce.end()));
  const auto cartesian_max_moment = declare_parameter<std::vector<double>>(
    "cartesian_impedance.max_moment",
    std::vector<double>(kCartesianMaxMoment.begin(), kCartesianMaxMoment.end()));
  const auto cartesian_tool_offset = declare_parameter<std::vector<double>>(
    "cartesian_impedance.tool_offset", std::vector<double>(kPoseSize, 0.0));
  if (!fillFixedArray(
      cartesian_stiffness, cartesian_config_.stiffness.data(), kPoseSize,
      "cartesian_impedance.stiffness", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.stiffness = kCartesianStiffness;
  }
  if (!fillFixedArray(
      cartesian_damping, cartesian_config_.damping.data(), kPoseSize,
      "cartesian_impedance.damping", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.damping = kCartesianDamping;
  }
  if (!fillFixedArray(
      cartesian_null_damping, cartesian_config_.nullspace_damping.data(), kJointCount,
      "cartesian_impedance.nullspace_damping", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.nullspace_damping = kCartesianNullDamping;
  }
  if (!fillFixedArray(
      cartesian_null_stiffness, cartesian_config_.nullspace_stiffness.data(), kJointCount,
      "cartesian_impedance.nullspace_stiffness", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.nullspace_stiffness = {};
  }
  if (!fillFixedArray(
      cartesian_max_force, cartesian_config_.max_force.data(), 3, "cartesian_impedance.max_force", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.max_force = kCartesianMaxForce;
  }
  if (!fillFixedArray(
      cartesian_max_moment, cartesian_config_.max_moment.data(), 3,
      "cartesian_impedance.max_moment", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using defaults", error.c_str());
    cartesian_config_.max_moment = kCartesianMaxMoment;
  }
  if (!fillFixedArray(
      cartesian_tool_offset, cartesian_config_.tool_offset.data(), kPoseSize,
      "cartesian_impedance.tool_offset", error))
  {
    RCLCPP_WARN(get_logger(), "%s; using zeros", error.c_str());
    cartesian_config_.tool_offset = {};
  }

  if (static_cast<int>(joint_names_.size()) != kJointCount) {
    RCLCPP_WARN(
      get_logger(), "joint_names size is %zu, expected %d; using default joint1..joint7",
      joint_names_.size(), kJointCount);
    joint_names_ = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"};
  }
  admittance_config_.joint_names = joint_names_;
  cartesian_config_.joint_names = joint_names_;

  const char * home = std::getenv("HOME");
  const std::string default_output_root = home == nullptr ?
    "/tmp/diana_identification" : std::string(home) + "/.ros/diana_identification";
  identification_config_.output_root = declare_parameter<std::string>(
    "identification.output_root", default_output_root);
  const int64_t configured_max_samples = declare_parameter<int64_t>(
    "identification.max_samples", 600000);
  identification_config_.max_samples = static_cast<size_t>(
    std::max<int64_t>(1024, configured_max_samples));
  identification_config_.endpoint_velocity_tolerance = declare_parameter<double>(
    "identification.endpoint_velocity_tolerance", 0.02);
  identification_config_.robot_id = robot_id_;
  identification_config_.robot_ip = robot_ip_;
  identification_config_.joint_names = joint_names_;
  identification_config_.install_rpy = admittance_config_.install_rpy;
  identification_config_.restore_push_period_ms = pushPeriodMs();
  identification_config_.servo_time = servo_time_;
  identification_config_.servo_lookahead = servo_lookahead_;
  identification_config_.servo_gain = servo_gain_;
  identification_config_.servo_reliable = servo_reliable_;
}

int DianaNode::pushPeriodMs() const
{
  constexpr int kMaxPeriodMs = 10;
  const int period = static_cast<int>(get_parameter("push_period_ms").as_int());
  if (period <= 0 || period > kMaxPeriodMs) {
    RCLCPP_WARN(
      get_logger(),
      "push_period_ms=%d cannot meet >=100 Hz; using %d ms",
      period, kMaxPeriodMs);
    return kMaxPeriodMs;
  }
  return period;
}

bool DianaNode::connectIfRequested()
{
  if (!get_parameter("connect_on_start").as_bool()) {
    return false;
  }
  const int period = pushPeriodMs();
  const ApiResult result = sdk_.connect(robot_ip_, period);
  if (!result.ok) {
    RCLCPP_ERROR(get_logger(), "Failed to connect to %s: %s", robot_ip_.c_str(), result.message.c_str());
    return false;
  }
  RCLCPP_INFO(
    get_logger(), "Connected to Diana at %s (setPushPeriod %d ms, joint_states from onState)",
    robot_ip_.c_str(), period);
  return true;
}

void DianaNode::enqueueJointStates(const RobotSnapshot & snap)
{
  if (!snap.valid) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (shutting_down_) {
      return;
    }
    pending_ = snap;
    pending_ready_ = true;
  }
  publish_cv_.notify_one();
}

void DianaNode::publishLoop()
{
  sensor_msgs::msg::JointState msg;
  msg.name = joint_names_;
  msg.position.resize(static_cast<size_t>(kJointCount));
  msg.velocity.resize(static_cast<size_t>(kJointCount));
  msg.effort.resize(static_cast<size_t>(kJointCount));

  while (true) {
    RobotSnapshot snap;
    {
      std::unique_lock<std::mutex> lock(publish_mutex_);
      publish_cv_.wait(lock, [this] { return shutting_down_ || pending_ready_; });
      if (shutting_down_) {
        return;
      }
      snap = pending_;
      pending_ready_ = false;
    }
    if (!snap.valid || joint_state_pub_ == nullptr) {
      continue;
    }
    msg.header.stamp = now();
    std::copy(snap.position.begin(), snap.position.end(), msg.position.begin());
    std::copy(snap.velocity.begin(), snap.velocity.end(), msg.velocity.begin());
    std::copy(snap.effort.begin(), snap.effort.end(), msg.effort.begin());
    joint_state_pub_->publish(msg);
    if (cartesian_state_pub_) {
      const CartesianImpedanceOutput state = cartesian_.latest();
      if (state.ok) {
        diana_msgs::msg::CartesianImpedanceState cartesian_msg;
        cartesian_msg.error = state.error;
        cartesian_msg.wrench = state.wrench;
        cartesian_msg.torque = state.torque;
        cartesian_msg.stiffness = state.stiffness;
        cartesian_msg.damping = state.damping;
        cartesian_msg.running = cartesian_.running();
        cartesian_state_pub_->publish(cartesian_msg);
      }
    }
  }
}

double DianaNode::pickServoParam(double msg_value, double default_value) const
{
  return msg_value > 0.0 ? msg_value : default_value;
}

bool DianaNode::fillJoints(
  const std::vector<double> & src, std::array<double, kJointCount> & dst, std::string & error) const
{
  if (static_cast<int>(src.size()) != kJointCount) {
    error = "expected " + std::to_string(kJointCount) + " joints, got " + std::to_string(src.size());
    return false;
  }
  std::copy(src.begin(), src.end(), dst.begin());
  return true;
}

bool DianaNode::fillPose(const double * src, std::array<double, kPoseSize> & dst, std::string & error) const
{
  if (src == nullptr) {
    error = "pose pointer is null";
    return false;
  }
  std::copy(src, src + kPoseSize, dst.begin());
  return true;
}

bool DianaNode::beginMotion(std::string & error, bool control_bridge)
{
  if (ros2_control_mode_ && !control_bridge) {
    error = "motion is owned by ros2_control";
    return false;
  }
  bool expected = false;
  if (!motion_busy_.compare_exchange_strong(expected, true)) {
    error = "another motion command is already running";
    return false;
  }
  return true;
}

void DianaNode::endMotion()
{
  motion_busy_ = false;
}

bool DianaNode::fillFixedArray(
  const std::vector<double> & src, double * dst, size_t expected, const char * name,
  std::string & error) const
{
  if (src.size() != expected) {
    error = std::string(name) + " expected " + std::to_string(expected) + " values, got " +
      std::to_string(src.size());
    return false;
  }
  std::copy(src.begin(), src.end(), dst);
  return true;
}

bool DianaNode::startAdmittance(std::string & error)
{
  if (!admittance_enable_) {
    error = "admittance is not enabled";
    return false;
  }
  if (!admittance_.loaded()) {
    error = "admittance model is not loaded";
    return false;
  }
  if (admittance_.running()) {
    error = "admittance loop is already running";
    return false;
  }
  if (!beginMotion(error)) {
    return false;
  }
  const ApiResult enable = sdk_.enableTorqueReceiver(true);
  if (!enable.ok) {
    endMotion();
    error = enable.message;
    return false;
  }
  if (!admittance_.start(
      [this]() { return sdk_.snapshot(); },
      [this](const double * torque, double duration) {
        return sdk_.sendTorqueRt(torque, duration);
      },
      [this](const std::string & message) {
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
      },
      [this](const std::string & message) { onAdmittanceFault(message); },
      error))
  {
    sdk_.enableTorqueReceiver(false);
    endMotion();
    return false;
  }
  return true;
}

void DianaNode::stopAdmittance()
{
  const bool was_running = admittance_.running();
  admittance_.stop();
  if (was_running && sdk_.connected()) {
    sdk_.enableTorqueReceiver(false);
  }
  if (was_running) {
    endMotion();
  }
}

void DianaNode::stopForceAndTorque()
{
  std::lock_guard<std::mutex> force_lock(force_mode_mutex_);
  if (force_mode_active_) {
    // Keep emergency stop/hold-brake cleanup immediate.  Normal
    // application-level force ramp-down and lift sequencing is owned by
    // the caller, not by this API wrapper.
    if (sdk_.connected()) {
      const ApiResult leave = sdk_.leaveForceMode(0);
      if (!leave.ok) {
        RCLCPP_WARN(get_logger(), "force cleanup leaveForceMode declined: %s", leave.message.c_str());
      }
    }
    force_mode_active_ = false;
    endMotion();
  }
  if (torque_receiver_user_) {
    if (sdk_.connected()) {
      sdk_.enableTorqueReceiver(false);
    }
    torque_receiver_user_ = false;
    endMotion();
  }
}

bool DianaNode::rejectTorqueLoopOwner(std::string & error) const
{
  if (admittance_.running()) {
    error = "admittance loop owns torque/force control";
    return true;
  }
  if (cartesian_.running()) {
    error = "cartesian impedance loop owns torque/force control";
    return true;
  }
  return false;
}

bool DianaNode::startCartesianImpedance(std::string & error)
{
  if (!cartesian_enable_) {
    error = "cartesian impedance is not enabled";
    return false;
  }
  if (!cartesian_.loaded()) {
    error = "cartesian impedance model is not loaded";
    return false;
  }
  if (cartesian_.running()) {
    error = "cartesian impedance loop is already running";
    return false;
  }
  if (admittance_.running()) {
    error = "admittance loop owns torque/force control";
    return false;
  }
  if (force_mode_active_) {
    error = "force mode is active";
    return false;
  }
  if (torque_receiver_user_) {
    error = "torque receiver is already enabled";
    return false;
  }
  if (!beginMotion(error)) {
    return false;
  }
  const ApiResult enable = sdk_.enableTorqueReceiver(true);
  if (!enable.ok) {
    endMotion();
    error = enable.message;
    return false;
  }
  if (!cartesian_.start(
      [this]() { return sdk_.snapshot(); },
      [this](const double * torque, double duration) {
        return sdk_.sendTorqueRt(torque, duration);
      },
      [this](const std::string & message) {
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
      },
      [this](const std::string & message) { onCartesianImpedanceFault(message); },
      error))
  {
    sdk_.enableTorqueReceiver(false);
    endMotion();
    return false;
  }
  return true;
}

void DianaNode::stopCartesianImpedance()
{
  const bool was_running = cartesian_.running();
  cartesian_.stop();
  if (was_running && sdk_.connected()) {
    sdk_.enableTorqueReceiver(false);
  }
  if (was_running) {
    endMotion();
  }
}

void DianaNode::onCartesianImpedanceFault(const std::string & message)
{
  RCLCPP_ERROR(get_logger(), "Cartesian impedance fault: %s", message.c_str());
  if (sdk_.connected()) {
    sdk_.enableTorqueReceiver(false);
    sdk_.stop();
  }
  endMotion();
}

void DianaNode::onStartCartesianImpedance(
  const std_srvs::srv::Trigger::Request::SharedPtr,
  std_srvs::srv::Trigger::Response::SharedPtr response)
{
  std::string error;
  if (!startCartesianImpedance(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  response->success = true;
  response->message = "cartesian impedance loop started";
}

void DianaNode::onStopCartesianImpedance(
  const std_srvs::srv::Trigger::Request::SharedPtr,
  std_srvs::srv::Trigger::Response::SharedPtr response)
{
  const bool was_running = cartesian_.running();
  stopCartesianImpedance();
  response->success = true;
  response->message = was_running ? "cartesian impedance loop stopped"
                                  : "cartesian impedance loop was not running";
}

void DianaNode::onSetCartesianImpedance(
  const diana_msgs::srv::SetCartesianImpedance::Request::SharedPtr request,
  diana_msgs::srv::SetCartesianImpedance::Response::SharedPtr response)
{
  if (!cartesian_.loaded()) {
    response->success = false;
    response->message = "cartesian impedance model is not loaded";
    return;
  }
  if (request->set_target && request->hold_current) {
    response->success = false;
    response->message = "set_target and hold_current cannot both be true";
    return;
  }
  if ((request->set_target || request->hold_current) && !cartesian_.running()) {
    response->success = false;
    response->message = "start cartesian impedance before changing the target pose";
    return;
  }
  std::string error;
  if (!cartesian_.setGains(request->stiffness, request->damping, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->set_target) {
    if (!cartesian_.setTargetPose(request->target_pose.data(), error)) {
      response->success = false;
      response->message = error;
      return;
    }
  }
  if (request->hold_current) {
    cartesian_.requestHold();
  }
  response->success = true;
  response->message = "cartesian impedance updated";
}

void DianaNode::onCartesianImpedanceTarget(const diana_msgs::msg::ServoL::SharedPtr msg)
{
  if (!cartesian_.running()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "cartesian impedance target ignored because the loop is stopped");
    return;
  }
  std::string error;
  if (!cartesian_.setTargetPose(msg->pose.data(), error)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
  }
}

void DianaNode::onAdmittanceFault(const std::string & message)
{
  RCLCPP_ERROR(get_logger(), "Admittance fault: %s", message.c_str());
  if (sdk_.connected()) {
    sdk_.enableTorqueReceiver(false);
    sdk_.stop();
  }
  endMotion();
}

ApiResult DianaNode::finishPlannedMove(const ApiResult & command_result, bool wait, double timeout)
{
  ApiResult result = command_result;
  if (result.ok && wait) {
    result = sdk_.waitUntilNotRunning(timeout);
  }
  endMotion();
  return result;
}

void DianaNode::fillTrigger(const ApiResult & result, std_srvs::srv::Trigger::Response & response) const
{
  response.success = result.ok;
  response.message = result.message;
}

void DianaNode::onServoJ(const diana_msgs::msg::ServoJ::SharedPtr msg)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) {
    bridge_lock.lock();
    if (!bridge_enabled_) return;
  }

  if (motion_busy_) {
    return;
  }
  const auto now_time = now();
  if (last_servo_j_time_.nanoseconds() != 0) {
    const double dt = (now_time - last_servo_j_time_).seconds();
    const double min_interval = pickServoParam(msg->min_interval, servo_min_interval_);
    if (dt < min_interval) {
      return;
    }
  }
  std::array<double, kJointCount> joints{};
  std::string error;
  if (!fillJoints(msg->positions, joints, error)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
    return;
  }
  last_servo_j_time_ = now_time;
  const ApiResult result = sdk_.servoJ(
    joints.data(), pickServoParam(msg->time, servo_time_),
    pickServoParam(msg->lookahead_time, servo_lookahead_), pickServoParam(msg->gain, servo_gain_),
    servo_reliable_);
  if (ros2_control_mode_) {
    if (result.ok) { bridge_last_command_ = std::chrono::steady_clock::now(); bridge_seen_command_ = true; }
    else { bridge_enabled_ = false; sdk_.stop(); }
  }
  if (!result.ok) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", result.message.c_str());
  }
}

void DianaNode::onServoL(const diana_msgs::msg::ServoL::SharedPtr msg)
{
  // A force-mode stroke owns the motion slot, but still needs low-rate ServoL
  // updates to follow the taught plane while the controller maintains contact
  // force. Ordinary planned motions remain mutually exclusive.
  if (motion_busy_ && !force_mode_active_) {
    return;
  }
  const auto now_time = now();
  if (last_servo_l_time_.nanoseconds() != 0) {
    const double dt = (now_time - last_servo_l_time_).seconds();
    const double min_interval = pickServoParam(msg->min_interval, servo_min_interval_);
    if (dt < min_interval) {
      return;
    }
  }
  std::array<double, kPoseSize> pose{};
  std::string error;
  if (!fillPose(msg->pose.data(), pose, error)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
    return;
  }
  last_servo_l_time_ = now_time;
  const double scale = msg->scale >= 0.0 ? msg->scale : servo_scale_;
  const ApiResult result = sdk_.servoL(
    pose.data(), pickServoParam(msg->time, servo_time_),
    pickServoParam(msg->lookahead_time, servo_lookahead_), pickServoParam(msg->gain, servo_gain_),
    scale, servo_reliable_);
  if (!result.ok) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", result.message.c_str());
  }
}

void DianaNode::onReleaseBrake(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) { bridge_lock.lock(); bridge_enabled_ = false; }

  stopAdmittance();
  stopCartesianImpedance();
  stopForceAndTorque();
  ApiResult result = sdk_.releaseBrake();
  if (result.ok && admittance_enable_) {
    std::string error;
    if (!startAdmittance(error)) {
      result.ok = false;
      result.message = "releaseBrake succeeded but admittance failed: " + error;
    } else {
      result.message = "releaseBrake succeeded; admittance 1 kHz loop started";
    }
  }
  fillTrigger(result, *response);
}

void DianaNode::onHoldBrake(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) { bridge_lock.lock(); bridge_enabled_ = false; }

  stopAdmittance();
  stopCartesianImpedance();
  stopForceAndTorque();
  fillTrigger(sdk_.holdBrake(), *response);
}

void DianaNode::onCleanError(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.cleanError(), *response);
}

void DianaNode::onResume(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.resume(), *response);
}

void DianaNode::onStop(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) { bridge_lock.lock(); bridge_enabled_ = false; }

  cancel_trajectory_ = true;
  cancel_identification_ = true;
  stopAdmittance();
  stopCartesianImpedance();
  stopForceAndTorque();
  fillTrigger(sdk_.stop(), *response);
}

void DianaNode::onWaitMove(
  const diana_msgs::srv::WaitMove::Request::SharedPtr request,
  diana_msgs::srv::WaitMove::Response::SharedPtr response)
{
  // This is the SDK manual's wait_move() helper semantics: wait until the
  // controller leaves state 0 (running), then issue stop() to terminate the
  // last servo/planned command before a control-mode transition.  It must not
  // be used to interrupt force mode or the torque-based admittance owner.
  {
    std::lock_guard<std::mutex> force_lock(force_mode_mutex_);
    if (force_mode_active_) {
      response->success = false;
      response->message = "wait_move is not valid while force mode is active; leave force mode first";
      return;
    }
  }
  if (admittance_.running()) {
    response->success = false;
    response->message = "wait_move is not valid while admittance owns the motion controller";
    return;
  }
  if (cartesian_.running()) {
    response->success = false;
    response->message = "wait_move is not valid while cartesian impedance owns the motion controller";
    return;
  }
  const ApiResult wait = sdk_.waitUntilNotRunning(request->timeout);
  if (!wait.ok) {
    response->success = false;
    response->message = wait.message;
    RCLCPP_WARN(get_logger(), "wait_move failed: %s", wait.message.c_str());
    return;
  }

  const ApiResult stop = sdk_.stop();
  response->success = stop.ok;
  response->message = stop.ok ? (wait.message + "; " + stop.message)
                              : (wait.message + "; stop failed: " + stop.message);
  if (!stop.ok) {
    RCLCPP_WARN(get_logger(), "wait_move stop failed: %s", stop.message.c_str());
  }
}

void DianaNode::onSetControlMode(
  const diana_msgs::srv::SetControlMode::Request::SharedPtr request,
  diana_msgs::srv::SetControlMode::Response::SharedPtr response)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) bridge_lock.lock();

  mode_e mode = T_MODE_POSITION;
  std::string error;
  if (!parseControlMode(request->mode_name, request->mode, mode, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.changeControlMode(mode);
  if (ros2_control_mode_) {
    bridge_enabled_ = result.ok; bridge_seen_command_ = false;
    bridge_last_command_ = std::chrono::steady_clock::now();
  }
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveJ(
  const diana_msgs::srv::MoveJ::Request::SharedPtr request,
  diana_msgs::srv::MoveJ::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kJointCount> joints{};
  if (!fillJoints(request->joints, joints, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  ApiResult result = sdk_.moveJToTarget(
    joints.data(), request->velocity, request->acceleration, request->zv_shaper_order,
    request->zv_shaper_frequency, request->zv_shaper_damping_ratio);
  if (result.ok && request->wait) {
    result = sdk_.waitUntilNotRunning(request->timeout);
  }
  endMotion();
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveL(
  const diana_msgs::srv::MoveL::Request::SharedPtr request,
  diana_msgs::srv::MoveL::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!fillPose(request->pose.data(), pose, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  ApiResult result = sdk_.moveLToPose(
    pose.data(), request->velocity, request->acceleration, request->zv_shaper_order,
    request->zv_shaper_frequency, request->zv_shaper_damping_ratio, request->avoid_singular);
  if (result.ok && request->wait) {
    result = sdk_.waitUntilNotRunning(request->timeout);
  }
  endMotion();
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveJToPose(
  const diana_msgs::srv::MoveJToPose::Request::SharedPtr request,
  diana_msgs::srv::MoveJToPose::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!fillPose(request->pose.data(), pose, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  ApiResult result = sdk_.moveJToPose(
    pose.data(), request->velocity, request->acceleration, request->zv_shaper_order,
    request->zv_shaper_frequency, request->zv_shaper_damping_ratio);
  if (result.ok && request->wait) {
    result = sdk_.waitUntilNotRunning(request->timeout);
  }
  endMotion();
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveLToTarget(
  const diana_msgs::srv::MoveLToTarget::Request::SharedPtr request,
  diana_msgs::srv::MoveLToTarget::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kJointCount> joints{};
  if (!fillJoints(request->joints, joints, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  ApiResult result = sdk_.moveLToTarget(
    joints.data(), request->velocity, request->acceleration, request->zv_shaper_order,
    request->zv_shaper_frequency, request->zv_shaper_damping_ratio, request->avoid_singular);
  if (result.ok && request->wait) {
    result = sdk_.waitUntilNotRunning(request->timeout);
  }
  endMotion();
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveTcp(
  const diana_msgs::srv::MoveTcp::Request::SharedPtr request,
  diana_msgs::srv::MoveTcp::Response::SharedPtr response)
{
  std::string error;
  tcp_direction_e direction = T_MOVE_X_UP;
  if (!parseTcpDirection(request->direction_name, request->direction, direction, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveTCP(direction, request->velocity, request->acceleration), request->wait, request->timeout);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onRotationTcp(
  const diana_msgs::srv::RotationTcp::Request::SharedPtr request,
  diana_msgs::srv::RotationTcp::Response::SharedPtr response)
{
  std::string error;
  tcp_direction_e direction = T_MOVE_X_UP;
  if (!parseTcpDirection(request->direction_name, request->direction, direction, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.rotationTCP(direction, request->velocity, request->acceleration), request->wait, request->timeout);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onMoveJoint(
  const diana_msgs::srv::MoveJoint::Request::SharedPtr request,
  diana_msgs::srv::MoveJoint::Response::SharedPtr response)
{
  std::string error;
  joint_direction_e direction = T_MOVE_UP;
  if (!parseJointDirection(request->direction_name, request->direction, direction, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->joint_index < 0 || request->joint_index >= kJointCount) {
    response->success = false;
    response->message = "joint_index must be in [0, 6]";
    return;
  }
  if (!beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveJoint(direction, request->joint_index, request->velocity, request->acceleration),
    request->wait, request->timeout);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onIsCollision(
  const diana_msgs::srv::IsCollision::Request::SharedPtr,
  diana_msgs::srv::IsCollision::Response::SharedPtr response)
{
  if (!sdk_.connected()) {
    response->success = false;
    response->message = "robot is not connected";
    response->collision = false;
    return;
  }
  response->success = true;
  response->collision = sdk_.isCollision();
  response->message = response->collision ? "collision detected" : "no collision";
}

void DianaNode::onEnableCollisionDetection(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  const ApiResult result = sdk_.enableCollisionDetection(request->data);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onSetJointCollision(
  const diana_msgs::srv::SetJointCollision::Request::SharedPtr request,
  diana_msgs::srv::SetJointCollision::Response::SharedPtr response)
{
  std::array<double, kJointCount> thresholds{};
  std::string error;
  if (!fillJoints(request->thresholds, thresholds, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.setJointCollision(thresholds.data());
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onSetCartCollision(
  const diana_msgs::srv::SetCartCollision::Request::SharedPtr request,
  diana_msgs::srv::SetCartCollision::Response::SharedPtr response)
{
  std::array<double, kPoseSize> thresholds{};
  std::string error;
  if (!fillPose(request->thresholds.data(), thresholds, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.setCartCollision(thresholds.data());
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onSetResultantCollision(
  const diana_msgs::srv::SetResultantCollision::Request::SharedPtr request,
  diana_msgs::srv::SetResultantCollision::Response::SharedPtr response)
{
  const ApiResult result = sdk_.setResultantCollision(request->force);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onSetCollisionLevel(
  const diana_msgs::srv::SetCollisionLevel::Request::SharedPtr request,
  diana_msgs::srv::SetCollisionLevel::Response::SharedPtr response)
{
  const ApiResult result = sdk_.setCollisionLevel(request->level);
  response->success = result.ok;
  response->message = result.message;
}

bool fillDamping(
  const std::vector<double> &ratios, double scalar, size_t count, std::vector<double> &out,
  std::string &error)
{
  if (ratios.empty()) {
    out.assign(count, scalar);
    return true;
  }
  if (ratios.size() != count) {
    error = "damping_ratios expected " + std::to_string(count) + " values, got " +
      std::to_string(ratios.size());
    return false;
  }
  out = ratios;
  return true;
}

void DianaNode::onSetJointImpeda(
  const diana_msgs::srv::SetJointImpeda::Request::SharedPtr request,
  diana_msgs::srv::SetJointImpeda::Response::SharedPtr response)
{
  std::array<double, kJointCount> stiffness{};
  std::vector<double> damping;
  std::string error;
  if (!fillJoints(request->stiffness, stiffness, error) ||
      !fillDamping(request->damping_ratios, request->damping_ratio, kJointCount, damping, error))
  {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.setJointImpeda(stiffness.data(), damping.data());
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onGetJointImpeda(
  const diana_msgs::srv::GetJointImpeda::Request::SharedPtr,
  diana_msgs::srv::GetJointImpeda::Response::SharedPtr response)
{
  std::array<double, kJointCount> stiffness{};
  std::array<double, kJointCount> damping{};
  const ApiResult result = sdk_.getJointImpeda(stiffness, damping);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    response->stiffness.assign(stiffness.begin(), stiffness.end());
    response->damping_ratios.assign(damping.begin(), damping.end());
    response->damping_ratio = damping[0];
  }
}

void DianaNode::onSetCartImpeda(
  const diana_msgs::srv::SetCartImpeda::Request::SharedPtr request,
  diana_msgs::srv::SetCartImpeda::Response::SharedPtr response)
{
  std::array<double, kPoseSize> stiffness{};
  std::vector<double> damping;
  std::string error;
  if (!fillPose(request->stiffness.data(), stiffness, error) ||
      !fillDamping(request->damping_ratios, request->damping_ratio, kPoseSize, damping, error))
  {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.setCartImpeda(stiffness.data(), damping.data());
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onGetCartImpeda(
  const diana_msgs::srv::GetCartImpeda::Request::SharedPtr,
  diana_msgs::srv::GetCartImpeda::Response::SharedPtr response)
{
  std::array<double, kPoseSize> stiffness{};
  std::array<double, kPoseSize> damping{};
  const ApiResult result = sdk_.getCartImpeda(stiffness, damping);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    std::copy(stiffness.begin(), stiffness.end(), response->stiffness.begin());
    response->damping_ratios.assign(damping.begin(), damping.end());
    response->damping_ratio = damping[0];
  }
}

void DianaNode::onSetCartImpedanceCoordinateType(
  const diana_msgs::srv::SetCartImpedanceCoordinateType::Request::SharedPtr request,
  diana_msgs::srv::SetCartImpedanceCoordinateType::Response::SharedPtr response)
{
  const ApiResult result = sdk_.setCartImpedanceCoordinateType(request->coordinate_type);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onGetCartImpedanceCoordinateType(
  const diana_msgs::srv::GetCartImpedanceCoordinateType::Request::SharedPtr,
  diana_msgs::srv::GetCartImpedanceCoordinateType::Response::SharedPtr response)
{
  int type = 0;
  const ApiResult result = sdk_.getCartImpedanceCoordinateType(type);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    response->coordinate_type = type;
  }
}

void DianaNode::onSetJointLockedInCartImpedanceMode(
  const diana_msgs::srv::SetJointLockedInCartImpedanceMode::Request::SharedPtr request,
  diana_msgs::srv::SetJointLockedInCartImpedanceMode::Response::SharedPtr response)
{
  const ApiResult result =
    sdk_.setJointLockedInCartImpedanceMode(request->locked, request->joint_index);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onGetJointLockedInCartImpedanceMode(
  const diana_msgs::srv::GetJointLockedInCartImpedanceMode::Request::SharedPtr,
  diana_msgs::srv::GetJointLockedInCartImpedanceMode::Response::SharedPtr response)
{
  bool locked = false;
  const ApiResult result = sdk_.getJointLockedInCartImpedanceMode(locked);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    response->locked = locked;
  }
}

void DianaNode::onEnterForceMode(
  const diana_msgs::srv::EnterForceMode::Request::SharedPtr request,
  diana_msgs::srv::EnterForceMode::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> force_lock(force_mode_mutex_);
  std::string error;
  if (rejectTorqueLoopOwner(error)) {
    response->success = false;
    response->message = error;
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected before SDK call: %s", error.c_str());
    return;
  }
  if (force_mode_active_) {
    response->success = false;
    response->message = "force mode is already active; leave it before entering again";
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected: force mode already active");
    return;
  }
  if (torque_receiver_user_) {
    response->success = false;
    response->message = "torque receiver is enabled; disable it before entering force mode";
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected: torque receiver is enabled");
    return;
  }
  int frame_type = 0;
  if (!parseFrameType(request->frame_type_name, request->frame_type, frame_type, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  std::array<double, 16> frame_matrix{
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  if (!request->frame_matrix.empty() &&
    !fillFixedArray(request->frame_matrix, frame_matrix.data(), 16, "frame_matrix", error))
  {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->max_approach_velocity <= 0.0) {
    response->success = false;
    response->message = "max_approach_velocity must be > 0";
    return;
  }
  if (request->max_allow_tcp_offset <= 0.0) {
    response->success = false;
    response->message = "max_allow_tcp_offset must be > 0";
    return;
  }
  // enterForceMode requires the controller to be stopped.  In particular,
  // reaching the final ServoL target does not necessarily mean that the
  // SDK's motion interpolator has released the motion owner.  The caller
  // should call ~/wait_move first; keep this preflight diagnostic here
  // so a direct service call gets an actionable reason instead of SDK error -1.
  const int robot_state = sdk_.robotState();
  if (robot_state < 0) {
    response->success = false;
    response->message = "getRobotState failed before enter_force_mode";
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected before SDK call: %s", response->message.c_str());
    return;
  }
  if (robot_state == 0) {
    response->success = false;
    response->message =
      "robot is still running (getRobotState=0); call ~/wait_move after the last ServoL "
      "before entering force mode";
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected before SDK call: %s", response->message.c_str());
    return;
  }
  if (robot_state == 6 || robot_state == 7) {
    response->success = false;
    response->message = "robot is in error state " + std::to_string(robot_state);
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected before SDK call: %s", response->message.c_str());
    return;
  }
  if (!beginMotion(error)) {
    response->success = false;
    response->message = error;
    RCLCPP_WARN(get_logger(), "enter_force_mode rejected before SDK call: %s", error.c_str());
    return;
  }
  std::array<double, 3> force_direction{};
  std::copy(request->force_direction.begin(), request->force_direction.end(), force_direction.begin());
  const ApiResult result = sdk_.enterForceMode(
    frame_type, frame_matrix.data(), force_direction.data(), request->force_value,
    request->max_approach_velocity, request->max_allow_tcp_offset);
  if (result.ok) {
    force_mode_active_ = true;
  } else {
    endMotion();
    const bool collision = sdk_.isCollision();
    RCLCPP_WARN(
      get_logger(), "enter_force_mode SDK call declined (pre_state=%d, collision=%s, frame=%d, "
      "force=%.3f N, direction=[%.3f %.3f %.3f], max_velocity=%.4f m/s, "
      "max_offset=%.4f m): %s",
      robot_state, collision ? "true" : "false", frame_type, request->force_value,
      request->force_direction[0], request->force_direction[1], request->force_direction[2],
      request->max_approach_velocity, request->max_allow_tcp_offset, result.message.c_str());
  }
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onLeaveForceMode(
  const diana_msgs::srv::LeaveForceMode::Request::SharedPtr request,
  diana_msgs::srv::LeaveForceMode::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> force_lock(force_mode_mutex_);
  mode_e mode = T_MODE_POSITION;
  std::string error;
  if (!parseControlMode(request->exit_mode_name, request->exit_mode, mode, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  // Keep this service as a direct wrapper around the SDK call.  Application
  // policies such as force ramp-down, retries, lifting, and a subsequent mode
  // transition belong to the caller.
  const ApiResult result = sdk_.leaveForceMode(static_cast<int>(mode));
  if (result.ok && force_mode_active_) {
    force_mode_active_ = false;
    endMotion();
  }
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onUpdateForce(
  const diana_msgs::srv::UpdateForce::Request::SharedPtr request,
  diana_msgs::srv::UpdateForce::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> force_lock(force_mode_mutex_);
  if (request->force_value <= 0.0) {
    response->success = false;
    response->message = "force_value must be > 0";
    return;
  }
  const ApiResult result = sdk_.updateForce(request->force_value);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onEnableTorqueReceiver(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  std::unique_lock<std::mutex> bridge_lock(bridge_mutex_, std::defer_lock);
  if (ros2_control_mode_) bridge_lock.lock();
  std::string error;
  if (rejectTorqueLoopOwner(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->data) {
    if (torque_receiver_user_) {
      response->success = true;
      response->message = "torque receiver already enabled";
      return;
    }
    if (!beginMotion(error, true)) {
      response->success = false;
      response->message = error;
      return;
    }
    const ApiResult result = sdk_.enableTorqueReceiver(true);
    if (result.ok) {
      torque_receiver_user_ = true;
    } else {
      endMotion();
    }
    response->success = result.ok;
    response->message = result.message;
    return;
  }
  const ApiResult result = sdk_.enableTorqueReceiver(false);
  if (torque_receiver_user_) {
    torque_receiver_user_ = false;
    endMotion();
  }
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onSendTorqueRt(
  const diana_msgs::srv::SendTorqueRt::Request::SharedPtr request,
  diana_msgs::srv::SendTorqueRt::Response::SharedPtr response)
{
  std::string error;
  if (rejectTorqueLoopOwner(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->duration <= 0.0) {
    response->success = false;
    response->message = "duration must be > 0";
    return;
  }
  std::array<double, kJointCount> torque{};
  if (!fillJoints(request->torque, torque, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = sdk_.sendTorqueRtWait(torque.data(), request->duration);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onForward(
  const diana_msgs::srv::ForwardKinematics::Request::SharedPtr request,
  diana_msgs::srv::ForwardKinematics::Response::SharedPtr response)
{
  std::array<double, kJointCount> joints{};
  std::array<double, kPoseSize> pose{};
  std::array<double, kPoseSize> active_tcp{};
  std::string error;
  if (!fillJoints(request->joints, joints, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->has_active_tcp) {
    std::copy(request->active_tcp.begin(), request->active_tcp.end(), active_tcp.begin());
  }
  const ApiResult result =
    sdk_.forward(joints.data(), pose.data(), request->has_active_tcp ? active_tcp.data() : nullptr);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    std::copy(pose.begin(), pose.end(), response->pose.begin());
  }
}

void DianaNode::onInverse(
  const diana_msgs::srv::InverseKinematics::Request::SharedPtr request,
  diana_msgs::srv::InverseKinematics::Response::SharedPtr response)
{
  std::array<double, kPoseSize> pose{};
  std::array<double, kJointCount> joints{};
  std::array<double, kPoseSize> active_tcp{};
  std::string error;
  if (!fillPose(request->pose.data(), pose, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->has_active_tcp) {
    std::copy(request->active_tcp.begin(), request->active_tcp.end(), active_tcp.begin());
  }
  const ApiResult result =
    sdk_.inverse(pose.data(), joints.data(), request->has_active_tcp ? active_tcp.data() : nullptr);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    response->joints.assign(joints.begin(), joints.end());
  }
}

void DianaNode::onInverseExt(
  const diana_msgs::srv::InverseExt::Request::SharedPtr request,
  diana_msgs::srv::InverseExt::Response::SharedPtr response)
{
  std::array<double, kJointCount> ref_joints{};
  std::array<double, kPoseSize> pose{};
  std::array<double, kJointCount> joints{};
  std::array<double, kPoseSize> active_tcp{};
  std::string error;
  if (!fillJoints(request->ref_joints, ref_joints, error) || !fillPose(request->pose.data(), pose, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  if (request->has_active_tcp) {
    std::copy(request->active_tcp.begin(), request->active_tcp.end(), active_tcp.begin());
  }
  const ApiResult result = sdk_.inverseExt(
    ref_joints.data(), pose.data(), joints.data(), request->has_active_tcp ? active_tcp.data() : nullptr);
  response->success = result.ok;
  response->message = result.message;
  if (result.ok) {
    response->joints.assign(joints.begin(), joints.end());
  }
}

rclcpp_action::GoalResponse DianaNode::handleFjtGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
  if (ros2_control_mode_) return rclcpp_action::GoalResponse::REJECT;
  if (!sdk_.connected()) {
    RCLCPP_ERROR(get_logger(), "Rejecting trajectory: robot is not connected");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->trajectory.points.empty()) {
    RCLCPP_ERROR(get_logger(), "Rejecting trajectory: no points");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (motion_busy_) {
    RCLCPP_ERROR(get_logger(), "Rejecting trajectory: another motion is running");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DianaNode::handleFjtCancel(const std::shared_ptr<GoalHandleFjt>)
{
  cancel_trajectory_ = true;
  sdk_.stop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void DianaNode::handleFjtAccepted(const std::shared_ptr<GoalHandleFjt> goal_handle)
{
  std::thread{std::bind(&DianaNode::executeFjt, this, goal_handle)}.detach();
}

bool DianaNode::mapTrajectoryPoint(
  const std::vector<std::string> & names, const std::vector<double> & positions,
  const std::array<double, kJointCount> & fallback, std::array<double, kJointCount> & out,
  std::string & error) const
{
  out = fallback;
  if (positions.size() != names.size()) {
    error = "trajectory point positions size does not match joint_names";
    return false;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto it = std::find(names.begin(), names.end(), joint_names_[i]);
    if (it == names.end()) {
      error = "trajectory is missing joint " + joint_names_[i];
      return false;
    }
    out[i] = positions[static_cast<size_t>(std::distance(names.begin(), it))];
  }
  return true;
}

void DianaNode::executeFjt(const std::shared_ptr<GoalHandleFjt> goal_handle)
{
  std::string error;
  auto result = std::make_shared<FollowJointTrajectory::Result>();
  if (!beginMotion(error)) {
    result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
    result->error_string = error;
    goal_handle->abort(result);
    return;
  }
  cancel_trajectory_ = false;

  const auto goal = goal_handle->get_goal();
  const auto & traj = goal->trajectory;
  const RobotSnapshot start_snap = sdk_.snapshot();
  std::array<double, kJointCount> start_pos = start_snap.position;

  std::vector<std::pair<double, std::array<double, kJointCount>>> samples;
  samples.reserve(traj.points.size() + 1);
  if (durationToSec(traj.points.front().time_from_start) > 1e-6) {
    samples.emplace_back(0.0, start_pos);
  }
  for (const auto & point : traj.points) {
    std::array<double, kJointCount> mapped{};
    if (!mapTrajectoryPoint(traj.joint_names, point.positions, start_pos, mapped, error)) {
      result->error_code = FollowJointTrajectory::Result::INVALID_JOINTS;
      result->error_string = error;
      endMotion();
      goal_handle->abort(result);
      return;
    }
    samples.emplace_back(durationToSec(point.time_from_start), mapped);
    start_pos = mapped;
  }

  const double dt = std::max(0.002, servo_time_);
  const double total_time = samples.back().first;
  rclcpp::Time t0 = now();
  size_t index = 0;

  while (rclcpp::ok()) {
    if (cancel_trajectory_ || goal_handle->is_canceling()) {
      sdk_.stop();
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      result->error_string = "canceled";
      endMotion();
      goal_handle->canceled(result);
      return;
    }

    const double t = (now() - t0).seconds();
    while (index + 1 < samples.size() && samples[index + 1].first <= t) {
      ++index;
    }

    std::array<double, kJointCount> cmd = samples[index].second;
    if (index + 1 < samples.size()) {
      const double t0s = samples[index].first;
      const double t1s = samples[index + 1].first;
      const double span = std::max(1e-6, t1s - t0s);
      cmd = lerp(samples[index].second, samples[index + 1].second, (t - t0s) / span);
    }

    const ApiResult servo_result =
      sdk_.servoJ(cmd.data(), servo_time_, servo_lookahead_, servo_gain_, servo_reliable_);
    if (!servo_result.ok) {
      sdk_.stop();
      result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
      result->error_string = servo_result.message;
      endMotion();
      goal_handle->abort(result);
      return;
    }

    auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
    const RobotSnapshot snap = sdk_.snapshot();
    feedback->header.stamp = now();
    feedback->joint_names = joint_names_;
    feedback->desired.positions.assign(cmd.begin(), cmd.end());
    feedback->actual.positions.assign(snap.position.begin(), snap.position.end());
    feedback->actual.velocities.assign(snap.velocity.begin(), snap.velocity.end());
    feedback->actual.effort.assign(snap.effort.begin(), snap.effort.end());
    feedback->error.positions.resize(static_cast<size_t>(kJointCount));
    for (int i = 0; i < kJointCount; ++i) {
      feedback->error.positions[static_cast<size_t>(i)] = cmd[i] - snap.position[static_cast<size_t>(i)];
    }
    goal_handle->publish_feedback(feedback);

    if (t >= total_time) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(dt));
  }

  const RobotSnapshot final_snap = sdk_.snapshot();
  const auto & goal_pos = samples.back().second;
  for (int i = 0; i < kJointCount; ++i) {
    if (std::abs(final_snap.position[static_cast<size_t>(i)] - goal_pos[i]) > goal_tolerance_) {
      result->error_code = FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED;
      result->error_string = "final joint " + joint_names_[static_cast<size_t>(i)] + " outside goal tolerance";
      endMotion();
      goal_handle->abort(result);
      return;
    }
  }

  result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
  result->error_string = "succeeded";
  endMotion();
  goal_handle->succeed(result);
}

void DianaNode::onGetRobotSnapshot(
  const diana_msgs::srv::GetRobotSnapshot::Request::SharedPtr,
  diana_msgs::srv::GetRobotSnapshot::Response::SharedPtr response)
{
  const RobotSnapshot snap = sdk_.snapshot();
  if (!snap.valid) {
    response->success = false;
    response->message = "no SDK snapshot yet";
    return;
  }
  response->success = true;
  response->message = "ok";
  response->stamp_ns = snap.stamp_ns;
  for (int i = 0; i < kJointCount; ++i) {
    response->position[static_cast<size_t>(i)] = snap.position[static_cast<size_t>(i)];
    response->velocity[static_cast<size_t>(i)] = snap.velocity[static_cast<size_t>(i)];
    response->effort[static_cast<size_t>(i)] = snap.effort[static_cast<size_t>(i)];
  }
  for (int i = 0; i < kPoseSize; ++i) {
    response->tcp_pose[static_cast<size_t>(i)] = snap.tcp_pose[static_cast<size_t>(i)];
  }
}

rclcpp_action::GoalResponse DianaNode::handleIdentificationGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const RunIdentificationTrajectory::Goal> goal)
{
  if (ros2_control_mode_) return rclcpp_action::GoalResponse::REJECT;
  if (!sdk_.connected()) {
    RCLCPP_ERROR(get_logger(), "Rejecting identification capture: robot is not connected");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->run_id.empty() || goal->trajectory.points.size() < 2 ||
    goal->experiment_type > RunIdentificationTrajectory::Goal::EXPERIMENT_PAYLOAD_SINGLE)
  {
    RCLCPP_ERROR(get_logger(), "Rejecting identification capture: invalid run metadata or trajectory");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (admittance_.running() || cartesian_.running() || force_mode_active_ ||
    torque_receiver_user_ || motion_busy_)
  {
    RCLCPP_ERROR(get_logger(), "Rejecting identification capture: another motion or torque owner is active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse DianaNode::handleIdentificationCancel(
  const std::shared_ptr<GoalHandleIdentification>)
{
  cancel_identification_ = true;
  sdk_.stop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void DianaNode::handleIdentificationAccepted(
  const std::shared_ptr<GoalHandleIdentification> goal_handle)
{
  std::lock_guard<std::mutex> lock(identification_thread_mutex_);
  if (identification_thread_.joinable()) {
    identification_thread_.join();
  }
  identification_thread_ =
    std::thread{std::bind(&DianaNode::executeIdentification, this, goal_handle)};
}

void DianaNode::executeIdentification(
  const std::shared_ptr<GoalHandleIdentification> goal_handle)
{
  auto result = std::make_shared<RunIdentificationTrajectory::Result>();
  std::string error;
  if (!beginMotion(error)) {
    result->success = false;
    result->message = error;
    goal_handle->abort(result);
    return;
  }
  cancel_identification_ = false;

  const auto goal = goal_handle->get_goal();
  DynamicsCaptureRequest request;
  request.run_id = goal->run_id;
  request.experiment_type = goal->experiment_type;
  request.trajectory = goal->trajectory;
  request.pre_roll = goal->pre_roll >= 0.0 ? goal->pre_roll : 1.0;
  request.post_roll = goal->post_roll >= 0.0 ? goal->post_roll : 1.0;
  request.push_period_ms = goal->push_period_ms > 0 ? goal->push_period_ms : 1;
  request.start_velocity = goal->start_velocity > 0.0 ? goal->start_velocity : 0.2;
  request.start_acceleration = goal->start_acceleration > 0.0 ? goal->start_acceleration : 0.4;
  request.max_tracking_error = goal->max_tracking_error > 0.0 ? goal->max_tracking_error : 0.05;

  const DynamicsCaptureOutcome outcome = dynamics_capture_runner_->run(
    identification_config_, request,
    [goal_handle](float progress, const std::string & phase, int64_t samples, double rate) {
      if (!goal_handle->is_active()) {
        return;
      }
      auto feedback = std::make_shared<RunIdentificationTrajectory::Feedback>();
      feedback->progress = progress;
      feedback->phase = phase;
      feedback->sample_count = samples;
      feedback->achieved_rate_hz = rate;
      goal_handle->publish_feedback(feedback);
    },
    [this, goal_handle]() {
      return cancel_identification_.load() || goal_handle->is_canceling();
    });

  result->success = outcome.success;
  result->message = outcome.message;
  result->session_path = outcome.session_path;
  result->sample_count = outcome.sample_count;
  result->dropped_samples = outcome.dropped_samples;
  result->achieved_rate_hz = outcome.achieved_rate_hz;
  result->mean_interval_ms = outcome.mean_interval_ms;
  result->p99_interval_ms = outcome.p99_interval_ms;
  result->max_interval_ms = outcome.max_interval_ms;
  for (size_t i = 0; i < outcome.max_tracking_error.size(); ++i) {
    result->max_tracking_error[i] = outcome.max_tracking_error[i];
  }

  const bool canceled = cancel_identification_.load() || goal_handle->is_canceling();
  endMotion();
  if (canceled) {
    result->success = false;
    result->message = "canceled";
    goal_handle->canceled(result);
  } else if (!outcome.success) {
    goal_handle->abort(result);
  } else {
    goal_handle->succeed(result);
  }
}

}  // namespace diana_bringup
