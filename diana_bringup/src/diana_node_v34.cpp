#include "diana_bringup/diana_node.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <string>

namespace diana_bringup
{
namespace
{

bool validToolName(const std::string &name, std::string &error)
{
  if (name.empty() || name.size() > 255) {
    error = "tool_name must be 1..255 bytes";
    return false;
  }
  return true;
}

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

bool parseConstrainType(
  const std::string &name, int32_t value, constrain_type_e &out, std::string &error)
{
  const std::string key = lowerCopy(name);
  if (!key.empty()) {
    if (key == "none" || key == "e_constrain_type_none") {
      out = E_CONSTRAIN_TYPE_NONE;
      return true;
    }
    if (key == "locked_j3" || key == "e_constrain_locked_j3") {
      out = E_CONSTRAIN_LOCKED_J3;
      return true;
    }
    if (key == "locked_j7" || key == "e_constrain_locked_j7") {
      out = E_CONSTRAIN_LOCKED_J7;
      return true;
    }
    error = "unknown constrain_type_name '" + name + "'";
    return false;
  }
  switch (value) {
    case E_CONSTRAIN_TYPE_NONE:
      out = E_CONSTRAIN_TYPE_NONE;
      return true;
    case E_CONSTRAIN_LOCKED_J3:
      out = E_CONSTRAIN_LOCKED_J3;
      return true;
    case E_CONSTRAIN_LOCKED_J7:
      out = E_CONSTRAIN_LOCKED_J7;
      return true;
    default:
      error = "unknown constrain_type " + std::to_string(value);
      return false;
  }
}

bool parseArmType(const std::string &name, uint8_t value, arm_type &out, std::string &error)
{
  const std::string key = lowerCopy(name);
  if (!key.empty()) {
    if (key == "unknown" || key == "t_type_unknown") {
      out = T_TYPE_UNKNOWN;
      return true;
    }
    if (key == "left" || key == "leftarm" || key == "t_type_leftarm") {
      out = T_TYPE_LEFTARM;
      return true;
    }
    if (key == "right" || key == "rightarm" || key == "t_type_rightarm") {
      out = T_TYPE_RIGHTARM;
      return true;
    }
    error = "unknown arm_name '" + name + "'";
    return false;
  }
  switch (value) {
    case T_TYPE_UNKNOWN:
      out = T_TYPE_UNKNOWN;
      return true;
    case T_TYPE_LEFTARM:
      out = T_TYPE_LEFTARM;
      return true;
    case T_TYPE_RIGHTARM:
      out = T_TYPE_RIGHTARM;
      return true;
    default:
      error = "unknown arm_type " + std::to_string(value);
      return false;
  }
}

const char *armTypeName(arm_type type)
{
  switch (type) {
    case T_TYPE_LEFTARM:
      return "left";
    case T_TYPE_RIGHTARM:
      return "right";
    case T_TYPE_UNKNOWN:
      return "unknown";
    default:
      return "unknown";
  }
}

template<typename Response>
void fillApi(const ApiResult &result, Response &response)
{
  response.success = result.ok;
  response.message = result.message;
}

}  // namespace

void DianaNode::onMoveLToPoseEx(
  const diana_msgs::srv::MoveLToPoseEx::Request::SharedPtr request,
  diana_msgs::srv::MoveLToPoseEx::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  constrain_type_e constrain = E_CONSTRAIN_TYPE_NONE;
  if (!fillPose(request->pose.data(), pose, error) ||
      !parseConstrainType(request->constrain_type_name, request->constrain_type, constrain, error) ||
      !beginMotion(error))
  {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveLToPoseEx(
      pose.data(), request->velocity, request->acceleration, request->zv_shaper_order,
      request->zv_shaper_frequency, request->zv_shaper_damping_ratio, constrain,
      request->constrain_value, request->avoid_singular),
    request->wait, request->timeout);
  fillApi(result, *response);
}

void DianaNode::onPowerOn(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.powerOn(), *response);
}

void DianaNode::onPowerOnConfirmation(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.powerOnConfirmation(), *response);
}

void DianaNode::onPowerOff(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.powerOff(), *response);
}

void DianaNode::onSetAvoidSingular(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  const ApiResult result = sdk_.setAvoidSingular(request->data);
  response->success = result.ok;
  response->message = result.message;
}

void DianaNode::onGetAvoidSingular(
  const diana_msgs::srv::GetAvoidSingular::Request::SharedPtr,
  diana_msgs::srv::GetAvoidSingular::Response::SharedPtr response)
{
  bool enabled = false;
  const ApiResult result = sdk_.getAvoidSingular(enabled);
  fillApi(result, *response);
  response->enabled = result.ok && enabled;
}

void DianaNode::onSetSafetySpeedLimit(
  const diana_msgs::srv::SetSafetySpeedLimit::Request::SharedPtr request,
  diana_msgs::srv::SetSafetySpeedLimit::Response::SharedPtr response)
{
  const ApiResult result = sdk_.setSafetySpeedLimit(
    request->joint_safety_speed.data(), request->tcp_safety_speed.data());
  fillApi(result, *response);
}

void DianaNode::onGetSafetySpeedLimit(
  const diana_msgs::srv::GetSafetySpeedLimit::Request::SharedPtr,
  diana_msgs::srv::GetSafetySpeedLimit::Response::SharedPtr response)
{
  std::array<double, kJointCount> joint{};
  std::array<double, kPoseSize> tcp{};
  const ApiResult result = sdk_.getSafetySpeedLimit(joint, tcp);
  fillApi(result, *response);
  if (result.ok) {
    response->joint_safety_speed = joint;
    response->tcp_safety_speed = tcp;
  }
}

void DianaNode::onGetTcpQuaternion(
  const diana_msgs::srv::GetTcpQuaternion::Request::SharedPtr,
  diana_msgs::srv::GetTcpQuaternion::Response::SharedPtr response)
{
  std::array<double, 7> pose{};
  const ApiResult result = sdk_.getTcpQuaternion(pose);
  fillApi(result, *response);
  if (result.ok) {
    response->pose = pose;
  }
}

void DianaNode::onAddTcpPose(
  const diana_msgs::srv::TcpPoseByName::Request::SharedPtr request,
  diana_msgs::srv::TcpPoseByName::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!validToolName(request->tool_name, error) || !fillPose(request->pose.data(), pose, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  fillApi(sdk_.addTcpPose(request->tool_name, pose.data()), *response);
}

void DianaNode::onSetTcpPoseByName(
  const diana_msgs::srv::TcpPoseByName::Request::SharedPtr request,
  diana_msgs::srv::TcpPoseByName::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!validToolName(request->tool_name, error) || !fillPose(request->pose.data(), pose, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  fillApi(sdk_.setTcpPoseByTcpName(request->tool_name, pose.data()), *response);
}

void DianaNode::onDeleteTcpPoseByName(
  const diana_msgs::srv::TcpName::Request::SharedPtr request,
  diana_msgs::srv::TcpName::Response::SharedPtr response)
{
  std::string error;
  if (!validToolName(request->tool_name, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  fillApi(sdk_.deleteTcpPoseByTcpName(request->tool_name), *response);
}

void DianaNode::onSwitchTcpPoseByName(
  const diana_msgs::srv::TcpName::Request::SharedPtr request,
  diana_msgs::srv::TcpName::Response::SharedPtr response)
{
  std::string error;
  if (!validToolName(request->tool_name, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  fillApi(sdk_.switchTcpPoseByTcpName(request->tool_name), *response);
}

void DianaNode::onSetArmType(
  const diana_msgs::srv::SetArmType::Request::SharedPtr request,
  diana_msgs::srv::SetArmType::Response::SharedPtr response)
{
  arm_type type = T_TYPE_UNKNOWN;
  std::string error;
  if (!parseArmType(request->arm_name, request->arm_type, type, error)) {
    response->success = false;
    response->message = error;
    return;
  }
  fillApi(sdk_.setArmType(type), *response);
}

void DianaNode::onGetArmType(
  const diana_msgs::srv::GetArmType::Request::SharedPtr,
  diana_msgs::srv::GetArmType::Response::SharedPtr response)
{
  arm_type type = T_TYPE_UNKNOWN;
  const ApiResult result = sdk_.getArmType(type);
  fillApi(result, *response);
  if (result.ok) {
    response->arm_type = static_cast<uint8_t>(type);
    response->arm_name = armTypeName(type);
  }
}

void DianaNode::onPauseTask(
  const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response)
{
  fillTrigger(sdk_.pauseTask(), *response);
}

void DianaNode::onGetPausePosition(
  const diana_msgs::srv::GetPausePosition::Request::SharedPtr,
  diana_msgs::srv::GetPausePosition::Response::SharedPtr response)
{
  std::array<double, kJointCount> joints{};
  const ApiResult result = sdk_.getPausePosition(joints);
  fillApi(result, *response);
  if (result.ok) {
    response->joints.assign(joints.begin(), joints.end());
  }
}

void DianaNode::onMoveJToTargetWhenPause(
  const diana_msgs::srv::PauseMoveJoints::Request::SharedPtr request,
  diana_msgs::srv::PauseMoveJoints::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kJointCount> joints{};
  if (!fillJoints(request->joints, joints, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveJToTargetWhenPause(joints.data(), request->velocity, request->acceleration),
    request->wait, request->timeout);
  fillApi(result, *response);
}

void DianaNode::onMoveJToPoseWhenPause(
  const diana_msgs::srv::PauseMovePose::Request::SharedPtr request,
  diana_msgs::srv::PauseMovePose::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!fillPose(request->pose.data(), pose, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveJToPoseWhenPause(pose.data(), request->velocity, request->acceleration),
    request->wait, request->timeout);
  fillApi(result, *response);
}

void DianaNode::onMoveLToTargetWhenPause(
  const diana_msgs::srv::PauseMoveJoints::Request::SharedPtr request,
  diana_msgs::srv::PauseMoveJoints::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kJointCount> joints{};
  if (!fillJoints(request->joints, joints, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveLToTargetWhenPause(joints.data(), request->velocity, request->acceleration),
    request->wait, request->timeout);
  fillApi(result, *response);
}

void DianaNode::onMoveLToPoseWhenPause(
  const diana_msgs::srv::PauseMovePose::Request::SharedPtr request,
  diana_msgs::srv::PauseMovePose::Response::SharedPtr response)
{
  std::string error;
  std::array<double, kPoseSize> pose{};
  if (!fillPose(request->pose.data(), pose, error) || !beginMotion(error)) {
    response->success = false;
    response->message = error;
    return;
  }
  const ApiResult result = finishPlannedMove(
    sdk_.moveLToPoseWhenPause(pose.data(), request->velocity, request->acceleration),
    request->wait, request->timeout);
  fillApi(result, *response);
}

}  // namespace diana_bringup
