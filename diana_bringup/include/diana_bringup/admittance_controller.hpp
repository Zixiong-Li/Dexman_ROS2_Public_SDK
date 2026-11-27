#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "diana_bringup/diana_sdk.hpp"

namespace diana_bringup
{

struct AdmittanceConfig
{
  std::string urdf_xml;
  std::vector<std::string> joint_names;
  std::array<double, 3> install_rpy{};
  std::array<double, kJointCount> damping{};
  double torque_scale{0.0};
  double send_duration_s{0.002};
  double velocity_limit{3.0};
  int cycle_hz{1000};
  int rt_priority{80};
  int max_consecutive_failures{50};
};

class AdmittanceController
{
public:
  using SnapshotFn = std::function<RobotSnapshot()>;
  using SendFn = std::function<ApiResult(const double * torque, double duration_s)>;
  using LogFn = std::function<void(const std::string & message)>;
  using FaultFn = std::function<void(const std::string & message)>;

  AdmittanceController();
  ~AdmittanceController();

  AdmittanceController(const AdmittanceController &) = delete;
  AdmittanceController & operator=(const AdmittanceController &) = delete;

  bool load(const AdmittanceConfig & config, std::string & error);
  bool start(SnapshotFn snapshot, SendFn send, LogFn log, FaultFn fault, std::string & error);
  void stop();
  bool running() const;
  bool loaded() const;

  std::array<double, 3> gravityInBase() const;
  std::array<double, kJointCount> lastTorque() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace diana_bringup
