#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "diana_bringup/diana_sdk.hpp"
#include "diana_bringup/dynamics_recorder.hpp"

namespace diana_bringup
{

struct DynamicsCaptureConfig
{
  std::string output_root;
  std::string robot_id;
  std::string robot_ip;
  std::vector<std::string> joint_names;
  std::array<double, 3> install_rpy{};
  int restore_push_period_ms{10};
  size_t max_samples{600000};
  double servo_time{0.002};
  double servo_lookahead{0.1};
  double servo_gain{300.0};
  bool servo_reliable{false};
  double endpoint_velocity_tolerance{0.02};
};

struct DynamicsCaptureRequest
{
  std::string run_id;
  uint8_t experiment_type{0};
  trajectory_msgs::msg::JointTrajectory trajectory;
  double pre_roll{1.0};
  double post_roll{1.0};
  int push_period_ms{1};
  double start_velocity{0.2};
  double start_acceleration{0.4};
  double max_tracking_error{0.05};
};

struct DynamicsCaptureOutcome
{
  bool success{false};
  std::string message;
  std::string session_path;
  int64_t sample_count{0};
  int64_t dropped_samples{0};
  double achieved_rate_hz{0.0};
  double mean_interval_ms{0.0};
  double p99_interval_ms{0.0};
  double max_interval_ms{0.0};
  std::array<double, kJointCount> max_tracking_error{};
};

class DynamicsCaptureRunner
{
public:
  using FeedbackFn = std::function<void(float, const std::string &, int64_t, double)>;
  using CancelFn = std::function<bool()>;

  DynamicsCaptureRunner(DianaSdk & sdk, DynamicsRecorder & recorder);

  DynamicsCaptureOutcome run(
    const DynamicsCaptureConfig & config, const DynamicsCaptureRequest & request,
    const FeedbackFn & feedback, const CancelFn & canceled);

private:
  DianaSdk & sdk_;
  DynamicsRecorder & recorder_;
};

}  // namespace diana_bringup
