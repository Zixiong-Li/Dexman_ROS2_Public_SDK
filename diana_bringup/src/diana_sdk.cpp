#include "diana_bringup/diana_sdk.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <utility>

namespace diana_bringup
{
namespace
{

std::mutex g_registry_mutex;
std::unordered_map<std::string, DianaSdk *> g_registry;

void registerClient(const std::string &ip, DianaSdk *client)
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  g_registry[ip] = client;
}

void unregisterClient(const std::string &ip, DianaSdk *client)
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  auto it = g_registry.find(ip);
  if (it != g_registry.end() && it->second == client) {
    g_registry.erase(it);
  }
}

DianaSdk *findClient(const char *ip)
{
  std::lock_guard<std::mutex> lock(g_registry_mutex);
  const std::string key = ip ? ip : "";
  auto it = g_registry.find(key);
  if (it != g_registry.end()) {
    return it->second;
  }
  if (g_registry.size() == 1) {
    return g_registry.begin()->second;
  }
  return nullptr;
}

}  // namespace

DianaSdk::DianaSdk() = default;

DianaSdk::~DianaSdk()
{
  disconnect();
}

const char *DianaSdk::ipCStr() const
{
  return ip_.empty() ? "" : ip_.c_str();
}

bool DianaSdk::connected() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return connected_;
}

RobotSnapshot DianaSdk::snapshot() const
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return snapshot_;
}

ApiResult DianaSdk::lastError() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  ApiResult result;
  result.ok = last_error_code_ >= 0;
  result.code = last_error_code_;
  result.message = last_error_message_;
  return result;
}

void DianaSdk::onError(int e, const char *ip)
{
  if (auto *client = findClient(ip)) {
    client->handleError(e);
  }
}

void DianaSdk::onState(StrRobotStateInfo *info, const char *ip)
{
  if (info == nullptr) {
    return;
  }
  if (auto *client = findClient(ip)) {
    client->handleState(info);
  }
}

void DianaSdk::handleError(int e)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_error_code_ = e;
  const char *msg = formatError(e, ipCStr());
  last_error_message_ = msg ? msg : ("error code " + std::to_string(e));
}

void DianaSdk::handleState(const StrRobotStateInfo *info)
{
  RobotSnapshot next;
  std::memcpy(next.position.data(), info->jointPos, sizeof(info->jointPos));
  std::memcpy(next.velocity.data(), info->jointAngularVel, sizeof(info->jointAngularVel));
  std::memcpy(next.effort.data(), info->jointTorque, sizeof(info->jointTorque));
  std::memcpy(next.current.data(), info->jointCurrent, sizeof(info->jointCurrent));
  std::memcpy(next.joint_force.data(), info->jointForce, sizeof(info->jointForce));
  std::memcpy(next.tcp_pose.data(), info->tcpPos, sizeof(info->tcpPos));
  std::memcpy(next.tcp_force.data(), info->tcpForce, sizeof(info->tcpForce));
  next.collision = info->bCollision;
  next.tcp_force_valid = info->bTcpForceValid;
  next.valid = true;
  next.trajectory_error_code = info->trajState.errorCode;
  next.controller_paused = info->trajState.isControllerPaused;
  next.safety_driving = info->trajState.isSafetyDriving;
  next.power_on = info->trajState.isPowerOn;
  next.error_code = info->errorInfo.errorCode;
  next.warning_code = info->warningInfo.warningCode;
  next.stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count();

  std::function<void(const RobotSnapshot &)> handler;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_ = next;
    handler = state_handler_;
  }
  if (handler) {
    handler(next);
  }
}

void DianaSdk::setStateHandler(std::function<void(const RobotSnapshot &)> handler)
{
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  state_handler_ = std::move(handler);
}

ApiResult DianaSdk::setPushPeriod(int period_ms)
{
  return lockedCall("setPushPeriod", [this, period_ms]() {
    return ::setPushPeriod(period_ms, ipCStr());
  });
}

ApiResult DianaSdk::makeResult(int code, const char *action) const
{
  ApiResult result;
  result.code = code;
  result.ok = (code >= 0);
  if (result.ok) {
    result.message = std::string(action) + " succeeded";
    return result;
  }
  const char *msg = formatError(code, ipCStr());
  if (msg == nullptr || std::strlen(msg) == 0) {
    const int last = getLastError(ipCStr());
    msg = formatError(last, ipCStr());
    result.code = last;
  }
  result.message = std::string(action) + " failed: " + (msg ? msg : std::to_string(code));
  return result;
}

ApiResult DianaSdk::notConnected() const
{
  ApiResult result;
  result.ok = false;
  result.code = -1;
  result.message = "robot is not connected";
  return result;
}

template<typename Fn>
ApiResult DianaSdk::lockedCall(const char *action, Fn &&fn)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_) {
    return notConnected();
  }
  return makeResult(fn(), action);
}

ApiResult DianaSdk::connect(const std::string &robot_ip, int push_period_ms)
{
  disconnect();

  srv_net_st netinfo{};
  initSrvNetInfo(&netinfo);
  std::snprintf(netinfo.SrvIp, sizeof(netinfo.SrvIp), "%s", robot_ip.c_str());

  {
    std::lock_guard<std::mutex> lock(mutex_);
    ip_ = robot_ip;
  }
  registerClient(robot_ip, this);

  const int ret = initSrv(&DianaSdk::onError, &DianaSdk::onState, &netinfo);
  if (ret != 0) {
    unregisterClient(robot_ip, this);
    std::lock_guard<std::mutex> lock(mutex_);
    ip_.clear();
    connected_ = false;
    return makeResult(ret, "initSrv");
  }

  if (push_period_ms > 0) {
    const int period_ret = ::setPushPeriod(push_period_ms, robot_ip.c_str());
    if (period_ret < 0) {
      destroySrv(robot_ip.c_str());
      unregisterClient(robot_ip, this);
      std::lock_guard<std::mutex> lock(mutex_);
      ip_.clear();
      connected_ = false;
      return makeResult(period_ret, "setPushPeriod");
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  connected_ = true;
  return makeResult(0, "initSrv");
}

void DianaSdk::disconnect()
{
  std::string ip;
  bool was_connected = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ip = ip_;
    was_connected = connected_;
    connected_ = false;
  }
  if (was_connected) {
    destroySrv(ip.c_str());
  }
  if (!ip.empty()) {
    unregisterClient(ip, this);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ip_.clear();
  }
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot_ = RobotSnapshot{};
}

ApiResult DianaSdk::releaseBrake()
{
  auto result = lockedCall("releaseBrake", [this]() { return ::releaseBrake(ipCStr()); });
  if (result.ok) {
    // SDK requires callers to wait ~2 s after unlocking before other commands.
    std::this_thread::sleep_for(std::chrono::seconds(2));
  }
  return result;
}

ApiResult DianaSdk::holdBrake()
{
  return lockedCall("holdBrake", [this]() { return ::holdBrake(ipCStr()); });
}

ApiResult DianaSdk::cleanError()
{
  return lockedCall("cleanErrorInfo", [this]() { return ::cleanErrorInfo(ipCStr()); });
}

ApiResult DianaSdk::resume()
{
  return lockedCall("resume", [this]() { return ::resume(ipCStr()); });
}

ApiResult DianaSdk::stop()
{
  return lockedCall("stop", [this]() { return ::stop(ipCStr()); });
}

ApiResult DianaSdk::changeControlMode(mode_e mode)
{
  return lockedCall("changeControlMode", [this, mode]() { return ::changeControlMode(mode, ipCStr()); });
}

ApiResult DianaSdk::enableTorqueReceiver(bool enable)
{
  return lockedCall("enableTorqueReceiver", [this, enable]() {
    return ::enableTorqueReceiver(enable, ipCStr());
  });
}

ApiResult DianaSdk::sendTorqueRt(const double *torque, double duration_s)
{
  if (torque == nullptr) {
    ApiResult result;
    result.ok = false;
    result.code = -1;
    result.message = "sendTorque_rt failed: torque pointer is null";
    return result;
  }

  std::array<double, kJointCount> cmd{};
  std::copy(torque, torque + kJointCount, cmd.begin());

  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    ApiResult result;
    result.ok = false;
    result.code = -1;
    result.message = "sendTorque_rt skipped: sdk busy";
    return result;
  }
  if (!connected_) {
    return notConnected();
  }
  return makeResult(::sendTorque_rt(cmd.data(), duration_s, ipCStr()), "sendTorque_rt");
}

ApiResult DianaSdk::sendTorqueRtWait(const double *torque, double duration_s)
{
  if (torque == nullptr) {
    ApiResult result;
    result.ok = false;
    result.code = -1;
    result.message = "sendTorque_rt failed: torque pointer is null";
    return result;
  }
  std::array<double, kJointCount> cmd{};
  std::copy(torque, torque + kJointCount, cmd.begin());
  return lockedCall("sendTorque_rt", [this, cmd, duration_s]() mutable {
    return ::sendTorque_rt(cmd.data(), duration_s, ipCStr());
  });
}

ApiResult DianaSdk::enterForceMode(
  int frame_type, const double *frame_matrix, const double *force_direction, double force_value,
  double max_approach_velocity, double max_allow_tcp_offset)
{
  return lockedCall(
    "enterForceMode",
    [this, frame_type, frame_matrix, force_direction, force_value, max_approach_velocity,
     max_allow_tcp_offset]() {
      return ::enterForceMode(
        frame_type, const_cast<double *>(frame_matrix), const_cast<double *>(force_direction),
        force_value, max_approach_velocity, max_allow_tcp_offset, ipCStr());
    });
}

ApiResult DianaSdk::leaveForceMode(int exit_mode)
{
  return lockedCall("leaveForceMode", [this, exit_mode]() {
    return ::leaveForceMode(exit_mode, ipCStr());
  });
}

ApiResult DianaSdk::updateForce(double force_value)
{
  return lockedCall("updateForce", [this, force_value]() {
    return ::updateForce(force_value, ipCStr());
  });
}

ApiResult DianaSdk::servoJ(
  const double *joints, double time, double lookahead_time, double gain, bool reliable)
{
  return lockedCall("servoJ", [this, joints, time, lookahead_time, gain, reliable]() {
    return ::servoJ_ex(const_cast<double *>(joints), time, lookahead_time, gain, reliable, ipCStr());
  });
}

ApiResult DianaSdk::servoL(
  const double *pose, double time, double lookahead_time, double gain, double scale, bool reliable)
{
  return lockedCall("servoL", [this, pose, time, lookahead_time, gain, scale, reliable]() {
    return ::servoL_ex(
      const_cast<double *>(pose), time, lookahead_time, gain, scale, reliable, nullptr, ipCStr());
  });
}

ApiResult DianaSdk::moveJToTarget(
  const double *joints, double vel, double acc, int zv_order, double zv_freq, double zv_damp)
{
  return lockedCall("moveJ", [this, joints, vel, acc, zv_order, zv_freq, zv_damp]() {
    return ::moveJToTarget(
      const_cast<double *>(joints), vel, acc, zv_order, zv_freq, zv_damp, ipCStr());
  });
}

ApiResult DianaSdk::moveLToPose(
  const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
  bool avoid_singular)
{
  return lockedCall(
    "moveL", [this, pose, vel, acc, zv_order, zv_freq, zv_damp, avoid_singular]() {
      return ::moveLToPose(
        const_cast<double *>(pose), vel, acc, nullptr, zv_order, zv_freq, zv_damp, avoid_singular,
        ipCStr());
    });
}

ApiResult DianaSdk::moveJToPose(
  const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp)
{
  return lockedCall("moveJToPose", [this, pose, vel, acc, zv_order, zv_freq, zv_damp]() {
    return ::moveJToPose(
      const_cast<double *>(pose), vel, acc, nullptr, zv_order, zv_freq, zv_damp, ipCStr());
  });
}

ApiResult DianaSdk::moveLToTarget(
  const double *joints, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
  bool avoid_singular)
{
  return lockedCall(
    "moveLToTarget", [this, joints, vel, acc, zv_order, zv_freq, zv_damp, avoid_singular]() {
      return ::moveLToTarget(
        const_cast<double *>(joints), vel, acc, zv_order, zv_freq, zv_damp, avoid_singular,
        ipCStr());
    });
}

ApiResult DianaSdk::moveLToPoseEx(
  const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
  constrain_type_e constrain, double constrain_value, bool avoid_singular)
{
  return lockedCall(
    "moveLToPose_ex",
    [this, pose, vel, acc, zv_order, zv_freq, zv_damp, constrain, constrain_value, avoid_singular]() {
      return ::moveLToPose_ex(
        const_cast<double *>(pose), vel, acc, nullptr, zv_order, zv_freq, zv_damp, constrain,
        constrain_value, avoid_singular, ipCStr());
    });
}

ApiResult DianaSdk::moveTCP(tcp_direction_e direction, double vel, double acc)
{
  return lockedCall("moveTCP", [this, direction, vel, acc]() {
    return ::moveTCP(direction, vel, acc, nullptr, ipCStr());
  });
}

ApiResult DianaSdk::rotationTCP(tcp_direction_e direction, double vel, double acc)
{
  return lockedCall("rotationTCP", [this, direction, vel, acc]() {
    return ::rotationTCP(direction, vel, acc, nullptr, ipCStr());
  });
}

ApiResult DianaSdk::moveJoint(joint_direction_e direction, int joint_index, double vel, double acc)
{
  return lockedCall("moveJoint", [this, direction, joint_index, vel, acc]() {
    return ::moveJoint(direction, joint_index, vel, acc, ipCStr());
  });
}

ApiResult DianaSdk::enableCollisionDetection(bool enable)
{
  return lockedCall("enableCollisionDetection", [this, enable]() {
    return ::enableCollisionDetection(enable, ipCStr());
  });
}

ApiResult DianaSdk::setJointCollision(const double *thresholds)
{
  return lockedCall("setJointCollision", [this, thresholds]() {
    return ::setJointCollision(const_cast<double *>(thresholds), ipCStr());
  });
}

ApiResult DianaSdk::setCartCollision(const double *thresholds)
{
  return lockedCall("setCartCollision", [this, thresholds]() {
    return ::setCartCollision(const_cast<double *>(thresholds), ipCStr());
  });
}

ApiResult DianaSdk::setResultantCollision(double force)
{
  return lockedCall("setResultantCollision", [this, force]() {
    return ::setResultantCollision(force, ipCStr());
  });
}

ApiResult DianaSdk::setCollisionLevel(int level)
{
  return lockedCall("setCollisionLevel", [this, level]() { return ::setCollisionLevel(level, ipCStr()); });
}

ApiResult DianaSdk::setJointImpeda(const double *stiffness, const double *damping_ratios)
{
  std::array<double, kJointCount> stiff{};
  std::array<double, kJointCount> damp{};
  std::copy(stiffness, stiffness + kJointCount, stiff.begin());
  std::copy(damping_ratios, damping_ratios + kJointCount, damp.begin());
  return lockedCall("setJointImpeda", [this, stiff, damp]() mutable {
    return ::setJointImpeda(stiff.data(), damp.data(), ipCStr());
  });
}

ApiResult DianaSdk::getJointImpeda(
  std::array<double, kJointCount> &stiffness, std::array<double, kJointCount> &damping_ratios)
{
  return lockedCall("getJointImpeda", [this, &stiffness, &damping_ratios]() {
    return ::getJointImpeda(stiffness.data(), damping_ratios.data(), ipCStr());
  });
}

ApiResult DianaSdk::setCartImpeda(const double *stiffness, const double *damping_ratios)
{
  std::array<double, kPoseSize> stiff{};
  std::array<double, kPoseSize> damp{};
  std::copy(stiffness, stiffness + kPoseSize, stiff.begin());
  std::copy(damping_ratios, damping_ratios + kPoseSize, damp.begin());
  return lockedCall("setCartImpeda", [this, stiff, damp]() mutable {
    return ::setCartImpeda(stiff.data(), damp.data(), ipCStr());
  });
}

ApiResult DianaSdk::getCartImpeda(
  std::array<double, kPoseSize> &stiffness, std::array<double, kPoseSize> &damping_ratios)
{
  return lockedCall("getCartImpeda", [this, &stiffness, &damping_ratios]() {
    return ::getCartImpeda(stiffness.data(), damping_ratios.data(), ipCStr());
  });
}

ApiResult DianaSdk::setCartImpedanceCoordinateType(int coordinate_type)
{
  return lockedCall("setCartImpedanceCoordinateType", [this, coordinate_type]() {
    return ::setCartImpedanceCoordinateType(coordinate_type, ipCStr());
  });
}

ApiResult DianaSdk::getCartImpedanceCoordinateType(int &coordinate_type)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_) {
    return notConnected();
  }
  const int ret = ::getCartImpedanceCoordinateType(ipCStr());
  if (ret < 0) {
    return makeResult(ret, "getCartImpedanceCoordinateType");
  }
  coordinate_type = ret;
  return makeResult(0, "getCartImpedanceCoordinateType");
}

ApiResult DianaSdk::setJointLockedInCartImpedanceMode(bool locked, int joint_index)
{
  return lockedCall("setJointLockedInCartImpedanceMode", [this, locked, joint_index]() {
    return ::setJointLockedInCartImpedanceMode(locked, joint_index, ipCStr());
  });
}

ApiResult DianaSdk::getJointLockedInCartImpedanceMode(bool &locked)
{
  return lockedCall("getJointLockedInCartImpedanceMode", [this, &locked]() {
    return ::getJointLockedInCartImpedanceMode(locked, ipCStr());
  });
}

ApiResult DianaSdk::forward(const double *joints, double *pose, double *active_tcp)
{
  return lockedCall("forward", [this, joints, pose, active_tcp]() {
    return ::forward(const_cast<double *>(joints), pose, active_tcp, ipCStr());
  });
}

ApiResult DianaSdk::inverse(const double *pose, double *joints, double *active_tcp)
{
  return lockedCall("inverse", [this, pose, joints, active_tcp]() {
    return ::inverse(const_cast<double *>(pose), joints, active_tcp, ipCStr());
  });
}

ApiResult DianaSdk::inverseExt(
  const double *ref_joints, const double *pose, double *joints, double *active_tcp)
{
  return lockedCall("inverse_ext", [this, ref_joints, pose, joints, active_tcp]() {
    return ::inverse_ext(
      const_cast<double *>(ref_joints), const_cast<double *>(pose), joints, active_tcp, ipCStr());
  });
}

ApiResult DianaSdk::powerOn()
{
  return lockedCall("powerOn", [this]() { return ::powerOn(ipCStr()); });
}

ApiResult DianaSdk::powerOnConfirmation()
{
  return lockedCall("powerOnConfirmation", [this]() { return ::powerOnConfirmation(ipCStr()); });
}

ApiResult DianaSdk::powerOff()
{
  return lockedCall("powerOff", [this]() { return ::powerOff(ipCStr()); });
}

ApiResult DianaSdk::setAvoidSingular(bool enable)
{
  return lockedCall("setAvoidSingular", [this, enable]() {
    return ::setAvoidSingular(enable, ipCStr());
  });
}

ApiResult DianaSdk::getAvoidSingular(bool &enable)
{
  return lockedCall("getAvoidSingular", [this, &enable]() {
    return ::getAvoidSingular(&enable, ipCStr());
  });
}

ApiResult DianaSdk::setSafetySpeedLimit(const double *joint_speed, const double *tcp_speed)
{
  std::array<double, kJointCount> joints{};
  std::array<double, kPoseSize> tcp{};
  std::copy(joint_speed, joint_speed + kJointCount, joints.begin());
  std::copy(tcp_speed, tcp_speed + kPoseSize, tcp.begin());
  return lockedCall("setSafetySpeedLimit", [this, joints, tcp]() mutable {
    return ::setSafetySpeedLimit(joints.data(), tcp.data(), ipCStr());
  });
}

ApiResult DianaSdk::getSafetySpeedLimit(
  std::array<double, kJointCount> &joint_speed, std::array<double, kPoseSize> &tcp_speed)
{
  return lockedCall("getSafetySpeedLimit", [this, &joint_speed, &tcp_speed]() {
    std::array<double, kJointCount> cart_buf{};
    const int ret = ::getSafetySpeedLimit(joint_speed.data(), cart_buf.data(), ipCStr());
    std::copy(cart_buf.begin(), cart_buf.begin() + kPoseSize, tcp_speed.begin());
    return ret;
  });
}

ApiResult DianaSdk::getTcpQuaternion(std::array<double, 7> &pose)
{
  return lockedCall("getTcp_with_Quaternions", [this, &pose]() {
    return ::getTcp_with_Quaternions(pose.data(), ipCStr());
  });
}

ApiResult DianaSdk::addTcpPose(const std::string &tool_name, const double *pose)
{
  return lockedCall("addTcpPose", [this, tool_name, pose]() {
    return ::addTcpPose(tool_name.c_str(), const_cast<double *>(pose), ipCStr());
  });
}

ApiResult DianaSdk::setTcpPoseByTcpName(const std::string &tool_name, const double *pose)
{
  return lockedCall("setTcpPoseByTcpName", [this, tool_name, pose]() {
    return ::setTcpPoseByTcpName(tool_name.c_str(), const_cast<double *>(pose), ipCStr());
  });
}

ApiResult DianaSdk::deleteTcpPoseByTcpName(const std::string &tool_name)
{
  return lockedCall("deleteTcpPoseByTcpName", [this, tool_name]() {
    return ::deleteTcpPoseByTcpName(tool_name.c_str(), ipCStr());
  });
}

ApiResult DianaSdk::switchTcpPoseByTcpName(const std::string &tool_name)
{
  return lockedCall("switchTcpPoseByTcpName", [this, tool_name]() {
    return ::switchTcpPoseByTcpName(tool_name.c_str(), ipCStr());
  });
}

ApiResult DianaSdk::setArmType(arm_type type)
{
  return lockedCall("setArmTypeWithIpAddr", [this, type]() {
    return ::setArmTypeWithIpAddr(type, ipCStr());
  });
}

ApiResult DianaSdk::getArmType(arm_type &type)
{
  return lockedCall("getArmTypeByIpAddr", [this, &type]() {
    return ::getArmTypeByIpAddr(&type, ipCStr());
  });
}

ApiResult DianaSdk::pauseTask()
{
  return lockedCall("pauseTask", [this]() { return ::pauseTask(ipCStr()); });
}

ApiResult DianaSdk::getPausePosition(std::array<double, kJointCount> &joints)
{
  return lockedCall("getPausePosition", [this, &joints]() {
    return ::getPausePosition(joints.data(), ipCStr());
  });
}

ApiResult DianaSdk::moveJToTargetWhenPause(const double *joints, double vel, double acc)
{
  return lockedCall("moveJToTargetWhenPause", [this, joints, vel, acc]() {
    return ::moveJToTargetWhenPause(const_cast<double *>(joints), vel, acc, ipCStr());
  });
}

ApiResult DianaSdk::moveJToPoseWhenPause(const double *pose, double vel, double acc)
{
  return lockedCall("moveJToPoseWhenPause", [this, pose, vel, acc]() {
    return ::moveJToPoseWhenPause(const_cast<double *>(pose), vel, acc, ipCStr());
  });
}

ApiResult DianaSdk::moveLToTargetWhenPause(const double *joints, double vel, double acc)
{
  return lockedCall("moveLToTargetWhenPause", [this, joints, vel, acc]() {
    return ::moveLToTargetWhenPause(const_cast<double *>(joints), vel, acc, ipCStr());
  });
}

ApiResult DianaSdk::moveLToPoseWhenPause(const double *pose, double vel, double acc)
{
  return lockedCall("moveLToPoseWhenPause", [this, pose, vel, acc]() {
    return ::moveLToPoseWhenPause(const_cast<double *>(pose), vel, acc, ipCStr());
  });
}

int DianaSdk::robotState()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_) {
    return -1;
  }
  return static_cast<int>(::getRobotState(ipCStr()));
}

bool DianaSdk::isCollision()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!connected_) {
    return false;
  }
  return ::isCollision(ipCStr());
}

ApiResult DianaSdk::waitUntilNotRunning(double timeout_sec)
{
  if (!connected()) {
    return notConnected();
  }

  // Allow the controller to enter the running state after accepting a command.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const auto start = std::chrono::steady_clock::now();
  while (true) {
    const int state = robotState();
    if (state < 0) {
      ApiResult result;
      result.ok = false;
      result.code = state;
      result.message = "getRobotState failed while waiting for motion";
      return result;
    }
    if (state != 0) {
      if (state == 6 || state == 7) {
        ApiResult result;
        result.ok = false;
        result.code = state;
        result.message = std::string("motion stopped in error state ") + std::to_string(state);
        return result;
      }
      return makeResult(0, "waitUntilNotRunning");
    }
    if (timeout_sec > 0.0) {
      const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      if (elapsed >= timeout_sec) {
        ApiResult result;
        result.ok = false;
        result.code = -1;
        result.message = "timed out waiting for motion to finish";
        return result;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

}  // namespace diana_bringup
