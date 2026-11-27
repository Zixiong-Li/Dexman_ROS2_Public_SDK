#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

#include "DianaAPI.h"

namespace diana_bringup
{

constexpr int kJointCount = DIANA_JOINT_COUNT;
constexpr int kPoseSize = TCP_POSE_SIZE;

struct RobotSnapshot
{
  std::array<double, kJointCount> position{};
  std::array<double, kJointCount> velocity{};
  std::array<double, kJointCount> effort{};
  std::array<double, kJointCount> current{};
  std::array<double, kJointCount> joint_force{};
  std::array<double, kPoseSize> tcp_pose{};
  std::array<double, kPoseSize> tcp_force{};
  bool collision{false};
  bool tcp_force_valid{false};
  bool valid{false};
  int trajectory_error_code{0};
  int controller_paused{0};
  int safety_driving{0};
  int power_on{0};
  int error_code{0};
  int warning_code{0};
  int64_t stamp_ns{0};
};

struct ApiResult
{
  bool ok{false};
  int code{0};
  std::string message;
};

class DianaSdk
{
public:
  DianaSdk();
  ~DianaSdk();

  DianaSdk(const DianaSdk &) = delete;
  DianaSdk &operator=(const DianaSdk &) = delete;

  ApiResult connect(const std::string &robot_ip, int push_period_ms);
  void disconnect();
  bool connected() const;
  void setStateHandler(std::function<void(const RobotSnapshot &)> handler);
  ApiResult setPushPeriod(int period_ms);

  const std::string &ip() const { return ip_; }
  const char *ipCStr() const;

  RobotSnapshot snapshot() const;
  ApiResult lastError() const;

  ApiResult releaseBrake();
  ApiResult holdBrake();
  ApiResult cleanError();
  ApiResult resume();
  ApiResult stop();
  ApiResult changeControlMode(mode_e mode);

  ApiResult enableTorqueReceiver(bool enable);
  // try_lock path for the 1 kHz admittance loop; skips if the API mutex is busy.
  ApiResult sendTorqueRt(const double *torque, double duration_s);
  // Blocking sendTorque_rt for low-rate ROS services.
  ApiResult sendTorqueRtWait(const double *torque, double duration_s);

  ApiResult enterForceMode(
    int frame_type, const double *frame_matrix, const double *force_direction, double force_value,
    double max_approach_velocity, double max_allow_tcp_offset);
  ApiResult leaveForceMode(int exit_mode);
  ApiResult updateForce(double force_value);

  ApiResult servoJ(
    const double *joints, double time, double lookahead_time, double gain, bool reliable);
  ApiResult servoL(
    const double *pose, double time, double lookahead_time, double gain, double scale,
    bool reliable);

  ApiResult moveJToTarget(
    const double *joints, double vel, double acc, int zv_order, double zv_freq, double zv_damp);
  ApiResult moveLToPose(
    const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
    bool avoid_singular);
  ApiResult moveJToPose(
    const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp);
  ApiResult moveLToTarget(
    const double *joints, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
    bool avoid_singular);
  ApiResult moveLToPoseEx(
    const double *pose, double vel, double acc, int zv_order, double zv_freq, double zv_damp,
    constrain_type_e constrain, double constrain_value, bool avoid_singular);
  ApiResult moveTCP(tcp_direction_e direction, double vel, double acc);
  ApiResult rotationTCP(tcp_direction_e direction, double vel, double acc);
  ApiResult moveJoint(joint_direction_e direction, int joint_index, double vel, double acc);

  ApiResult enableCollisionDetection(bool enable);
  ApiResult setJointCollision(const double *thresholds);
  ApiResult setCartCollision(const double *thresholds);
  ApiResult setResultantCollision(double force);
  ApiResult setCollisionLevel(int level);

  ApiResult setJointImpeda(const double *stiffness, const double *damping_ratios);
  ApiResult getJointImpeda(
    std::array<double, kJointCount> &stiffness, std::array<double, kJointCount> &damping_ratios);
  ApiResult setCartImpeda(const double *stiffness, const double *damping_ratios);
  ApiResult getCartImpeda(
    std::array<double, kPoseSize> &stiffness, std::array<double, kPoseSize> &damping_ratios);
  ApiResult setCartImpedanceCoordinateType(int coordinate_type);
  ApiResult getCartImpedanceCoordinateType(int &coordinate_type);
  ApiResult setJointLockedInCartImpedanceMode(bool locked, int joint_index);
  ApiResult getJointLockedInCartImpedanceMode(bool &locked);

  ApiResult forward(const double *joints, double *pose, double *active_tcp);
  ApiResult inverse(const double *pose, double *joints, double *active_tcp);
  ApiResult inverseExt(
    const double *ref_joints, const double *pose, double *joints, double *active_tcp);

  ApiResult powerOn();
  ApiResult powerOnConfirmation();
  ApiResult powerOff();
  ApiResult setAvoidSingular(bool enable);
  ApiResult getAvoidSingular(bool &enable);
  ApiResult setSafetySpeedLimit(const double *joint_speed, const double *tcp_speed);
  ApiResult getSafetySpeedLimit(
    std::array<double, kJointCount> &joint_speed, std::array<double, kPoseSize> &tcp_speed);
  ApiResult getTcpQuaternion(std::array<double, 7> &pose);
  ApiResult addTcpPose(const std::string &tool_name, const double *pose);
  ApiResult setTcpPoseByTcpName(const std::string &tool_name, const double *pose);
  ApiResult deleteTcpPoseByTcpName(const std::string &tool_name);
  ApiResult switchTcpPoseByTcpName(const std::string &tool_name);
  ApiResult setArmType(arm_type type);
  ApiResult getArmType(arm_type &type);
  ApiResult pauseTask();
  ApiResult getPausePosition(std::array<double, kJointCount> &joints);
  ApiResult moveJToTargetWhenPause(const double *joints, double vel, double acc);
  ApiResult moveJToPoseWhenPause(const double *pose, double vel, double acc);
  ApiResult moveLToTargetWhenPause(const double *joints, double vel, double acc);
  ApiResult moveLToPoseWhenPause(const double *pose, double vel, double acc);

  // 0 running, 1 paused, 2 idle, 3 free-driving, 4 zero-space-free-driving,
  // 5 hold-brake, 6 error, 7 handling-error, 8 rescue-mode. Negative on failure.
  int robotState();
  bool isCollision();

  ApiResult waitUntilNotRunning(double timeout_sec);

private:
  static void onError(int e, const char *ip);
  static void onState(StrRobotStateInfo *info, const char *ip);

  void handleError(int e);
  void handleState(const StrRobotStateInfo *info);
  ApiResult makeResult(int code, const char *action) const;
  ApiResult notConnected() const;

  template<typename Fn>
  ApiResult lockedCall(const char *action, Fn &&fn);

  mutable std::mutex mutex_;
  mutable std::mutex snapshot_mutex_;
  std::string ip_;
  bool connected_{false};
  RobotSnapshot snapshot_{};
  std::function<void(const RobotSnapshot &)> state_handler_;
  int last_error_code_{0};
  std::string last_error_message_;
};

}  // namespace diana_bringup
