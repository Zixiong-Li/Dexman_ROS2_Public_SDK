#include "diana_bringup/dynamics_capture_runner.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>
#include <utility>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace diana_bringup
{
namespace
{

using SteadyClock = std::chrono::steady_clock;

struct Point
{
  double time{0.0};
  std::array<double, kJointCount> q{};
  std::array<double, kJointCount> dq{};
  std::array<double, kJointCount> ddq{};
  bool has_dq{false};
  bool has_ddq{false};
};

class PushPeriodGuard
{
public:
  PushPeriodGuard(DianaSdk & sdk, int restore_period)
  : sdk_(sdk), restore_period_(restore_period) {}
  ~PushPeriodGuard()
  {
    if (restore_period_ > 0) {
      sdk_.setPushPeriod(restore_period_);
    }
  }

private:
  DianaSdk & sdk_;
  int restore_period_;
};

class IdentificationRunLock
{
public:
  IdentificationRunLock()
  {
    fd_ = ::open("/tmp/diana_identification_motion.lock", O_CREAT | O_RDWR, 0660);
    if (fd_ < 0) {
      error_ = "cannot open identification motion lock: " + std::string(std::strerror(errno));
      return;
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      error_ = errno == EWOULDBLOCK ?
        "another Diana identification trajectory is already active on this host" :
        "cannot acquire identification motion lock: " + std::string(std::strerror(errno));
      ::close(fd_);
      fd_ = -1;
    }
  }

  ~IdentificationRunLock()
  {
    if (fd_ >= 0) {
      ::flock(fd_, LOCK_UN);
      ::close(fd_);
    }
  }

  bool acquired() const
  {
    return fd_ >= 0;
  }

  const std::string & error() const
  {
    return error_;
  }

private:
  int fd_{-1};
  std::string error_;
};

double durationToSec(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1e-9;
}

int64_t steadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    SteadyClock::now().time_since_epoch()).count();
}

std::string sanitize(const std::string & value)
{
  std::string out;
  out.reserve(value.size());
  for (const unsigned char c : value) {
    if (std::isalnum(c) || c == '-' || c == '_') {
      out.push_back(static_cast<char>(c));
    }
  }
  return out.empty() ? "run" : out;
}

std::string timestampString()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t raw = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&raw, &tm);
  std::ostringstream out;
  out << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return out.str();
}

std::string yamlQuote(const std::string & value)
{
  std::string out = "\"";
  for (const char c : value) {
    if (c == '\\' || c == '"') {
      out.push_back('\\');
    }
    out.push_back(c);
  }
  out.push_back('"');
  return out;
}

const char * experimentName(uint8_t type)
{
  switch (type) {
    case 0: return "arm_train";
    case 1: return "arm_validate";
    case 2: return "payload_empty";
    case 3: return "payload_loaded";
    case 4: return "payload_single";
    default: return "unknown";
  }
}

uint64_t hashTrajectory(const std::vector<Point> & points)
{
  uint64_t hash = 1469598103934665603ULL;
  auto add = [&hash](const void * data, size_t size) {
      const auto * bytes = static_cast<const unsigned char *>(data);
      for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= 1099511628211ULL;
      }
    };
  for (const Point & point : points) {
    add(&point.time, sizeof(point.time));
    add(point.q.data(), point.q.size() * sizeof(double));
  }
  return hash;
}

std::array<double, kJointCount> interpolate(
  const std::array<double, kJointCount> & a,
  const std::array<double, kJointCount> & b, double alpha)
{
  std::array<double, kJointCount> out{};
  const double t = std::clamp(alpha, 0.0, 1.0);
  for (size_t i = 0; i < out.size(); ++i) {
    out[i] = a[i] + (b[i] - a[i]) * t;
  }
  return out;
}

std::array<double, kJointCount> trajectoryPositionAt(
  const std::vector<Point> & points, double time)
{
  if (time <= points.front().time) {
    return points.front().q;
  }
  if (time >= points.back().time) {
    return points.back().q;
  }
  const auto upper = std::upper_bound(
    points.begin(), points.end(), time,
    [](double value, const Point & point) {return value < point.time;});
  const Point & before = *(upper - 1);
  const Point & after = *upper;
  return interpolate(before.q, after.q, (time - before.time) / (after.time - before.time));
}

bool mapValues(
  const std::vector<std::string> & requested_names, const std::vector<std::string> & joint_names,
  const std::vector<double> & values, std::array<double, kJointCount> & mapped)
{
  if (values.size() != requested_names.size() || joint_names.size() != kJointCount) {
    return false;
  }
  for (size_t joint = 0; joint < joint_names.size(); ++joint) {
    const auto it = std::find(requested_names.begin(), requested_names.end(), joint_names[joint]);
    if (it == requested_names.end()) {
      return false;
    }
    mapped[joint] = values[static_cast<size_t>(std::distance(requested_names.begin(), it))];
  }
  return true;
}

bool convertTrajectory(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::vector<std::string> & joint_names, std::vector<Point> & points, std::string & error)
{
  if (trajectory.points.size() < 2) {
    error = "identification trajectory needs at least two points";
    return false;
  }
  points.clear();
  points.reserve(trajectory.points.size());
  const double time_offset = durationToSec(trajectory.points.front().time_from_start);
  double previous = -1.0;
  for (const auto & source : trajectory.points) {
    Point point;
    point.time = durationToSec(source.time_from_start) - time_offset;
    if (point.time < 0.0 || point.time <= previous) {
      error = "trajectory time_from_start must be strictly increasing";
      return false;
    }
    if (!mapValues(trajectory.joint_names, joint_names, source.positions, point.q)) {
      error = "trajectory positions must contain all configured Diana joints";
      return false;
    }
    if (!source.velocities.empty()) {
      point.has_dq = mapValues(trajectory.joint_names, joint_names, source.velocities, point.dq);
      if (!point.has_dq) {
        error = "trajectory velocities do not match joint_names";
        return false;
      }
    }
    if (!source.accelerations.empty()) {
      point.has_ddq = mapValues(trajectory.joint_names, joint_names, source.accelerations,
            point.ddq);
      if (!point.has_ddq) {
        error = "trajectory accelerations do not match joint_names";
        return false;
      }
    }
    previous = point.time;
    points.push_back(point);
  }
  return true;
}

bool validateStationaryEndpoints(
  const std::vector<Point> & points, const std::vector<std::string> & joint_names,
  double tolerance, std::string & error)
{
  if (!std::isfinite(tolerance) || tolerance < 0.0) {
    error = "identification.endpoint_velocity_tolerance must be finite and non-negative";
    return false;
  }
  const double start_dt = points[1].time - points[0].time;
  const double end_dt = points.back().time - points[points.size() - 2].time;
  for (size_t joint = 0; joint < kJointCount; ++joint) {
    const double start_fd = std::abs((points[1].q[joint] - points[0].q[joint]) / start_dt);
    const double end_fd = std::abs(
      (points.back().q[joint] - points[points.size() - 2].q[joint]) / end_dt);
    const double start_declared = points.front().has_dq ? std::abs(points.front().dq[joint]) : 0.0;
    const double end_declared = points.back().has_dq ? std::abs(points.back().dq[joint]) : 0.0;
    const double start_velocity = std::max(start_fd, start_declared);
    const double end_velocity = std::max(end_fd, end_declared);
    if (start_velocity > tolerance || end_velocity > tolerance) {
      const bool start_failed = start_velocity >= end_velocity;
      std::ostringstream message;
      message << "trajectory " << (start_failed ? "start" : "end") <<
        " is not stationary on " << joint_names[joint] << ": " <<
        (start_failed ? start_velocity : end_velocity) << " rad/s exceeds " << tolerance <<
        " rad/s; regenerate the trajectory with a smooth endpoint ramp";
      error = message.str();
      return false;
    }
  }
  return true;
}

bool sleepCancelable(double seconds, const DynamicsCaptureRunner::CancelFn & canceled)
{
  const auto deadline = SteadyClock::now() + std::chrono::duration<double>(std::max(0.0, seconds));
  while (SteadyClock::now() < deadline) {
    if (canceled && canceled()) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

void computeStatistics(
  const std::vector<DynamicsSample> & samples, DynamicsCaptureOutcome & outcome)
{
  outcome.sample_count = static_cast<int64_t>(samples.size());
  if (samples.size() < 2) {
    return;
  }
  std::vector<double> intervals;
  intervals.reserve(samples.size() - 1);
  for (size_t i = 1; i < samples.size(); ++i) {
    const int64_t delta = samples[i].measured.stamp_ns - samples[i - 1].measured.stamp_ns;
    if (delta > 0) {
      intervals.push_back(static_cast<double>(delta) * 1e-6);
    }
  }
  if (intervals.empty()) {
    return;
  }
  double sum = 0.0;
  for (const double value : intervals) {
    sum += value;
    outcome.max_interval_ms = std::max(outcome.max_interval_ms, value);
  }
  outcome.mean_interval_ms = sum / static_cast<double>(intervals.size());
  outcome.achieved_rate_hz = outcome.mean_interval_ms >
    0.0 ? 1000.0 / outcome.mean_interval_ms : 0.0;
  std::sort(intervals.begin(), intervals.end());
  const size_t p99_index = std::min(
    intervals.size() - 1, static_cast<size_t>(std::ceil(0.99 * intervals.size())) - 1);
  outcome.p99_interval_ms = intervals[p99_index];
}

bool writeTrajectoryCsv(const std::filesystem::path & path, const std::vector<Point> & points)
{
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << "time_s";
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",q" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",dq" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",ddq" << i;
  }
  out << '\n' << std::setprecision(17);
  for (const Point & point : points) {
    out << point.time;
    for (const double value : point.q) {
      out << ',' << value;
    }
    for (const double value : point.dq) {
      if (point.has_dq) {out << ',' << value;} else {out << ',';}
    }
    for (const double value : point.ddq) {
      if (point.has_ddq) {out << ',' << value;} else {out << ',';}
    }
    out << '\n';
  }
  return static_cast<bool>(out);
}

bool writeSamplesCsv(
  const std::filesystem::path & path, const std::vector<DynamicsSample> & samples)
{
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << "sequence,stamp_ns,command_stamp_ns";
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",q" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",dq" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",tau" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",current" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",joint_force" << i;
  }
  for (int i = 1; i <= kJointCount; ++i) {
    out << ",command_q" << i;
  }
  out <<
    ",collision,trajectory_error_code,controller_paused,safety_driving,power_on,error_code,warning_code\n";
  out << std::setprecision(17);
  for (const DynamicsSample & sample : samples) {
    const RobotSnapshot & measured = sample.measured;
    out << sample.sequence << ',' << measured.stamp_ns << ',' << sample.command_stamp_ns;
    for (const double value : measured.position) {
      out << ',' << value;
    }
    for (const double value : measured.velocity) {
      out << ',' << value;
    }
    for (const double value : measured.effort) {
      out << ',' << value;
    }
    for (const double value : measured.current) {
      out << ',' << value;
    }
    for (const double value : measured.joint_force) {
      out << ',' << value;
    }
    for (const double value : sample.commanded_position) {
      out << ',' << value;
    }
    out << ',' << (measured.collision ? 1 : 0)
        << ',' << measured.trajectory_error_code
        << ',' << measured.controller_paused
        << ',' << measured.safety_driving
        << ',' << measured.power_on
        << ',' << measured.error_code
        << ',' << measured.warning_code << '\n';
  }
  return static_cast<bool>(out);
}

bool writeMetadata(
  const std::filesystem::path & path, const DynamicsCaptureConfig & config,
  const DynamicsCaptureRequest & request, const std::vector<Point> & points,
  const DynamicsCaptureOutcome & outcome)
{
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  std::ostringstream hash;
  hash << std::hex << std::setw(16) << std::setfill('0') << hashTrajectory(points);
  out << std::setprecision(17);
  out << "schema_version: 1\n";
  out << "run_id: " << yamlQuote(request.run_id) << '\n';
  out << "experiment_type: " << yamlQuote(experimentName(request.experiment_type)) << '\n';
  out << "robot_id: " << yamlQuote(config.robot_id) << '\n';
  out << "robot_ip: " << yamlQuote(config.robot_ip) << '\n';
  out << "joint_names: [";
  for (size_t i = 0; i < config.joint_names.size(); ++i) {
    if (i != 0) {out << ", ";}
    out << yamlQuote(config.joint_names[i]);
  }
  out << "]\ninstallation_rpy: [" << config.install_rpy[0] << ", "
      << config.install_rpy[1] << ", " << config.install_rpy[2] << "]\n";
  out << "trajectory_hash: " << yamlQuote(hash.str()) << '\n';
  out << "push_period_ms: " << request.push_period_ms << '\n';
  out << "pre_roll_s: " << request.pre_roll << '\n';
  out << "post_roll_s: " << request.post_roll << '\n';
  out << "tracking_reference_delay_s: " <<
    std::max(0.0, config.servo_lookahead) + std::max(0.002, config.servo_time) << '\n';
  out << "success: " << (outcome.success ? "true" : "false") << '\n';
  out << "message: " << yamlQuote(outcome.message) << '\n';
  out << "sample_count: " << outcome.sample_count << '\n';
  out << "dropped_samples: " << outcome.dropped_samples << '\n';
  out << "achieved_rate_hz: " << outcome.achieved_rate_hz << '\n';
  out << "mean_interval_ms: " << outcome.mean_interval_ms << '\n';
  out << "p99_interval_ms: " << outcome.p99_interval_ms << '\n';
  out << "max_interval_ms: " << outcome.max_interval_ms << '\n';
  out << "max_tracking_error: [";
  for (size_t i = 0; i < outcome.max_tracking_error.size(); ++i) {
    if (i != 0) {out << ", ";}
    out << outcome.max_tracking_error[i];
  }
  out << "]\n";
  return static_cast<bool>(out);
}

}  // namespace

DynamicsCaptureRunner::DynamicsCaptureRunner(DianaSdk & sdk, DynamicsRecorder & recorder)
: sdk_(sdk), recorder_(recorder)
{
}

DynamicsCaptureOutcome DynamicsCaptureRunner::run(
  const DynamicsCaptureConfig & config, const DynamicsCaptureRequest & request,
  const FeedbackFn & feedback, const CancelFn & canceled)
{
  DynamicsCaptureOutcome outcome;
  if (!sdk_.connected()) {
    outcome.message = "robot is not connected";
    return outcome;
  }
  if (request.push_period_ms < 1 || request.push_period_ms > 10) {
    outcome.message = "push_period_ms must be in [1, 10]";
    return outcome;
  }
  if (config.joint_names.size() != kJointCount) {
    outcome.message = "joint_names must contain seven joints";
    return outcome;
  }

  std::vector<Point> points;
  if (!convertTrajectory(request.trajectory, config.joint_names, points, outcome.message)) {
    return outcome;
  }
  if (!validateStationaryEndpoints(
      points, config.joint_names, config.endpoint_velocity_tolerance, outcome.message))
  {
    return outcome;
  }
  IdentificationRunLock run_lock;
  if (!run_lock.acquired()) {
    outcome.message = run_lock.error();
    return outcome;
  }
  const double total_time = points.back().time;
  const double expected_samples =
    (std::max(0.0, request.pre_roll) + total_time + std::max(0.0, request.post_roll)) *
    1000.0 / static_cast<double>(request.push_period_ms);
  const size_t capacity = std::min(
    config.max_samples,
      std::max<size_t>(1024, static_cast<size_t>(std::ceil(expected_samples * 1.5)) + 256));
  if (capacity < static_cast<size_t>(std::ceil(expected_samples))) {
    outcome.message = "identification.max_samples is too small for this trajectory";
    return outcome;
  }

  const std::filesystem::path session =
    std::filesystem::path(config.output_root) /
    sanitize(config.robot_id.empty() ? "diana7" : config.robot_id) /
    (timestampString() + "_" + sanitize(request.run_id));
  std::error_code fs_error;
  std::filesystem::create_directories(session, fs_error);
  if (fs_error) {
    outcome.message = "cannot create session directory: " + fs_error.message();
    return outcome;
  }
  outcome.session_path = session.string();

  auto emit = [&](float progress, const std::string & phase, int64_t sample_count = -1) {
      if (feedback) {
        const int64_t count = sample_count >= 0 ?
          sample_count : static_cast<int64_t>(recorder_.sampleCount());
        feedback(progress, phase, count, 0.0);
      }
    };

  emit(0.0F, "moving_to_start");
  const ApiResult mode = sdk_.changeControlMode(T_MODE_POSITION);
  if (!mode.ok) {
    outcome.message = mode.message;
    writeMetadata(session / "metadata.yaml", config, request, points, outcome);
    return outcome;
  }
  const ApiResult move = sdk_.moveJToTarget(
    points.front().q.data(), request.start_velocity > 0.0 ? request.start_velocity : 0.2,
    request.start_acceleration > 0.0 ? request.start_acceleration : 0.4, 0, 0.0, 0.0);
  if (!move.ok) {
    outcome.message = move.message;
    writeMetadata(session / "metadata.yaml", config, request, points, outcome);
    return outcome;
  }
  const ApiResult wait = sdk_.waitUntilNotRunning(120.0);
  if (!wait.ok || (canceled && canceled())) {
    sdk_.stop();
    outcome.message = canceled && canceled() ? "canceled" : wait.message;
    writeMetadata(session / "metadata.yaml", config, request, points, outcome);
    return outcome;
  }

  const ApiResult push_period = sdk_.setPushPeriod(request.push_period_ms);
  if (!push_period.ok) {
    outcome.message = push_period.message;
    writeMetadata(session / "metadata.yaml", config, request, points, outcome);
    return outcome;
  }
  PushPeriodGuard push_guard(sdk_, config.restore_push_period_ms);

  const int64_t pre_roll_command_stamp = steadyNowNs();
  recorder_.setCommand(points.front().q, pre_roll_command_stamp);
  recorder_.start(capacity);
  emit(0.02F, "pre_roll");
  bool canceled_run = !sleepCancelable(request.pre_roll, canceled);
  std::string failure;

  const auto start = SteadyClock::now();
  const int64_t start_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    start.time_since_epoch()).count();
  auto next_cycle = start;
  size_t segment = 0;
  const double cycle_seconds = std::max(0.002, config.servo_time);
  const double tracking_reference_delay =
    std::max(0.0, config.servo_lookahead) + cycle_seconds;
  while (!canceled_run && failure.empty()) {
    if (canceled && canceled()) {
      canceled_run = true;
      break;
    }
    const double elapsed = std::chrono::duration<double>(SteadyClock::now() - start).count();
    while (segment + 1 < points.size() && points[segment + 1].time <= elapsed) {
      ++segment;
    }
    std::array<double, kJointCount> command = points[segment].q;
    if (segment + 1 < points.size()) {
      const double span = std::max(1e-9, points[segment + 1].time - points[segment].time);
      command = interpolate(points[segment].q, points[segment + 1].q,
          (elapsed - points[segment].time) / span);
    }
    const int64_t command_stamp = steadyNowNs();
    recorder_.setCommand(command, command_stamp);
    const ApiResult servo = sdk_.servoJ(
      command.data(), config.servo_time, config.servo_lookahead, config.servo_gain,
      config.servo_reliable);
    if (!servo.ok) {
      failure = servo.message;
      break;
    }

    const RobotSnapshot snapshot = sdk_.snapshot();
    if (snapshot.collision) {
      failure = "collision detected during identification trajectory";
      break;
    }
    if (snapshot.trajectory_error_code != 0 || snapshot.error_code != 0) {
      failure = "controller reported an error during identification trajectory";
      break;
    }
    if (snapshot.controller_paused || snapshot.safety_driving || !snapshot.power_on) {
      failure = "controller left the normal powered running state";
      break;
    }
    const double snapshot_elapsed = static_cast<double>(snapshot.stamp_ns - start_ns) * 1e-9;
    const auto tracking_reference = trajectoryPositionAt(
      points, snapshot_elapsed - tracking_reference_delay);
    for (size_t i = 0; i < tracking_reference.size(); ++i) {
      const double error = std::abs(tracking_reference[i] - snapshot.position[i]);
      outcome.max_tracking_error[i] = std::max(outcome.max_tracking_error[i], error);
      if (request.max_tracking_error > 0.0 && error > request.max_tracking_error) {
        failure = "delay-compensated tracking error exceeded limit on " +
          config.joint_names[i];
        break;
      }
    }
    emit(
      static_cast<float>(0.05 + 0.9 * std::min(1.0, elapsed / std::max(total_time, 1e-9))),
      "executing");
    if (elapsed >= total_time) {
      break;
    }
    next_cycle += std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(cycle_seconds));
    std::this_thread::sleep_until(next_cycle);
  }

  if (canceled_run || !failure.empty()) {
    sdk_.stop();
  } else {
    recorder_.setCommand(points.back().q, steadyNowNs());
    emit(0.96F, "post_roll");
    canceled_run = !sleepCancelable(request.post_roll, canceled);
    if (canceled_run) {
      sdk_.stop();
    }
  }

  const size_t dropped = recorder_.droppedSamples();
  std::vector<DynamicsSample> samples = recorder_.take();
  outcome.dropped_samples = static_cast<int64_t>(dropped);
  computeStatistics(samples, outcome);

  if (canceled_run) {
    outcome.message = "canceled";
  } else if (!failure.empty()) {
    outcome.message = failure;
  } else if (outcome.dropped_samples != 0) {
    outcome.message = "capture buffer overflowed";
  } else if (outcome.achieved_rate_hz < 0.9 * (1000.0 / request.push_period_ms)) {
    outcome.message = "capture frequency was below 90% of requested rate";
  } else if (outcome.p99_interval_ms > 2.5 * request.push_period_ms) {
    outcome.message = "capture P99 interval exceeded 2.5x requested period";
  } else {
    outcome.success = true;
    outcome.message = "capture completed";
  }

  if (!writeSamplesCsv(session / "samples.csv", samples) ||
    !writeTrajectoryCsv(session / "trajectory.csv", points))
  {
    outcome.success = false;
    outcome.message = "failed to write capture CSV files";
  }
  if (!writeMetadata(session / "metadata.yaml", config, request, points, outcome)) {
    outcome.success = false;
    outcome.message = "failed to write metadata.yaml";
  }
  emit(1.0F, outcome.success ? "complete" : "failed", outcome.sample_count);
  return outcome;
}

}  // namespace diana_bringup
