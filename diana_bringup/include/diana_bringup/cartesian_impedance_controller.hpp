#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "diana_bringup/diana_sdk.hpp"

namespace diana_bringup
{

// Joint friction is about 4 N·m (~8 N at a 0.5 m lever). A 2 cm push at
// 800 N/m is 16 N, so the arm returns. max_force / max_moment are the
// safety clamps; the error clamps stay wider than max_force / K.
inline constexpr std::array<double, 6> kCartesianStiffness{
  {800.0, 800.0, 800.0, 40.0, 40.0, 40.0}};
inline constexpr std::array<double, 6> kCartesianDamping{
  {80.0, 80.0, 80.0, 2.5, 2.5, 2.5}};
inline constexpr std::array<double, 3> kCartesianMaxForce{{40.0, 40.0, 40.0}};
inline constexpr std::array<double, 3> kCartesianMaxMoment{{8.0, 8.0, 8.0}};
inline constexpr double kCartesianMaxLinearError = 0.10;
inline constexpr double kCartesianMaxAngularError = 0.40;
inline constexpr std::array<double, kJointCount> kCartesianNullDamping{
  {1.0, 1.0, 0.5, 0.5, 0.2, 0.2, 0.2}};

struct CartesianImpedanceConfig
{
  std::string urdf_xml;
  std::vector<std::string> joint_names;
  // tool0 to impedance frame, [x, y, z, rx, ry, rz] meters + axis-angle.
  std::array<double, kPoseSize> tool_offset{};
  std::array<double, kPoseSize> stiffness{kCartesianStiffness};
  std::array<double, kPoseSize> damping{kCartesianDamping};
  std::array<double, kJointCount> nullspace_damping{kCartesianNullDamping};
  std::array<double, kJointCount> nullspace_stiffness{};
  std::array<double, 3> max_force{kCartesianMaxForce};
  std::array<double, 3> max_moment{kCartesianMaxMoment};
  double max_linear_error{kCartesianMaxLinearError};
  double max_angular_error{kCartesianMaxAngularError};
  double send_duration_s{0.002};
  double velocity_limit{3.0};
  double snapshot_timeout_s{0.005};
  int cycle_hz{1000};
  int rt_priority{80};
  int max_consecutive_failures{50};
};

struct CartesianImpedanceOutput
{
  // Unclamped end-effector error: xyz meters, rpy rotation vector radians.
  std::array<double, kPoseSize> error{};
  // Wrench after clamps, in the current end-effector frame.
  std::array<double, kPoseSize> wrench{};
  std::array<double, kJointCount> torque{};
  std::array<double, kPoseSize> stiffness{};
  std::array<double, kPoseSize> damping{};
  bool ok{false};
};

class CartesianImpedanceController
{
public:
  using SnapshotFn = std::function<RobotSnapshot()>;
  using SendFn = std::function<ApiResult(const double * torque, double duration_s)>;
  using LogFn = std::function<void(const std::string & message)>;
  using FaultFn = std::function<void(const std::string & message)>;

  CartesianImpedanceController();
  ~CartesianImpedanceController();

  CartesianImpedanceController(const CartesianImpedanceController &) = delete;
  CartesianImpedanceController & operator=(const CartesianImpedanceController &) = delete;

  bool load(const CartesianImpedanceConfig & config, std::string & error);
  bool start(SnapshotFn snapshot, SendFn send, LogFn log, FaultFn fault, std::string & error);
  void stop();
  bool running() const;
  bool loaded() const;

  bool setGains(
    const std::array<double, kPoseSize> & stiffness,
    const std::array<double, kPoseSize> & damping, std::string & error);
  // Base-frame pose [x, y, z, rx, ry, rz], meters + axis-angle.
  bool setTargetPose(const double * pose, std::string & error);
  void requestHold();

  // Uses the current gain/target command. Do not call this while the realtime loop is running.
  bool compute(const RobotSnapshot & snap, CartesianImpedanceOutput & out, std::string & error);
  CartesianImpedanceOutput latest() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace diana_bringup
