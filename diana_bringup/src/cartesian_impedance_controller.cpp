#include "pinocchio/fwd.hpp"

#include "diana_bringup/cartesian_impedance_controller.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <sstream>
#include <thread>
#include <utility>

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/model.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/spatial/explog.hpp"

namespace diana_bringup
{
namespace
{

constexpr double kSingularDamping = 0.05;

void addDuration(timespec & ts, long period_ns)
{
  ts.tv_nsec += period_ns;
  while (ts.tv_nsec >= 1000000000L) {
    ts.tv_nsec -= 1000000000L;
    ts.tv_sec += 1;
  }
}

bool finiteArray(const double * values, int n)
{
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

bool nonNegativeArray(const double * values, int n, const char * name, std::string & error)
{
  if (!finiteArray(values, n)) {
    error = std::string(name) + " must be finite";
    return false;
  }
  for (int i = 0; i < n; ++i) {
    if (values[i] < 0.0) {
      error = std::string(name) + " must be >= 0";
      return false;
    }
  }
  return true;
}

Eigen::Vector3d clampComponents(const Eigen::Vector3d & value, const std::array<double, 3> & limit)
{
  Eigen::Vector3d out = value;
  for (int i = 0; i < 3; ++i) {
    out[i] = std::clamp(out[i], -limit[static_cast<size_t>(i)], limit[static_cast<size_t>(i)]);
  }
  return out;
}

Eigen::Vector3d clampSymmetric(const Eigen::Vector3d & value, double limit)
{
  Eigen::Vector3d out = value;
  for (int i = 0; i < 3; ++i) {
    out[i] = std::clamp(out[i], -limit, limit);
  }
  return out;
}

std::string formatPose(const Eigen::Vector3d & position, const Eigen::Matrix3d & rotation)
{
  const Eigen::Vector3d rot = pinocchio::log3(rotation);
  std::ostringstream oss;
  oss.setf(std::ios::fixed);
  oss.precision(4);
  oss << "[" << position.x() << ", " << position.y() << ", " << position.z() << ", " << rot.x()
      << ", " << rot.y() << ", " << rot.z() << "]";
  return oss.str();
}

}  // namespace

struct CartesianImpedanceController::Impl
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  struct Command
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    std::array<double, kPoseSize> stiffness{};
    std::array<double, kPoseSize> damping{};
    std::array<double, kJointCount> nullspace_damping{};
    std::array<double, kJointCount> nullspace_stiffness{};
    Eigen::Vector3d p_des{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d R_des{Eigen::Matrix3d::Identity()};
    std::array<double, kJointCount> q_hold{};
    bool capture_hold{false};
  };

  CartesianImpedanceConfig config{};
  pinocchio::Model model{};
  pinocchio::Data data{pinocchio::Model{}};
  pinocchio::SE3 tool_offset{pinocchio::SE3::Identity()};
  pinocchio::FrameIndex tool_frame{0};
  std::array<int, kJointCount> q_index{};
  std::array<int, kJointCount> v_index{};
  std::array<double, kJointCount> effort_limit{
    235.0, 235.0, 111.0, 111.0, 54.0, 54.0, 54.0};
  Eigen::VectorXd q{};
  Eigen::VectorXd v{};
  long period_ns{1000000L};
  int64_t snapshot_timeout_ns{5000000};

  Command command{};
  CartesianImpedanceOutput latest{};
  std::mutex command_mutex;
  std::mutex state_mutex;

  SnapshotFn snapshot_fn;
  SendFn send_fn;
  LogFn log_fn;
  FaultFn fault_fn;

  std::thread thread;
  std::mutex lifecycle_mutex;
  std::atomic<bool> running{false};
  std::atomic<bool> loaded{false};

  bool mapJoints(std::string & error)
  {
    if (static_cast<int>(config.joint_names.size()) != kJointCount) {
      error = "cartesian impedance joint_names must have 7 entries";
      return false;
    }
    if (model.nv < kJointCount || model.nq < kJointCount) {
      error = "pinocchio model nv/nq is smaller than 7";
      return false;
    }
    for (int i = 0; i < kJointCount; ++i) {
      const std::string & name = config.joint_names[static_cast<size_t>(i)];
      if (!model.existJointName(name)) {
        error = "pinocchio model is missing joint " + name;
        return false;
      }
      const pinocchio::JointIndex jid = model.getJointId(name);
      const int idx_q = static_cast<int>(model.idx_qs[jid]);
      const int idx_v = static_cast<int>(model.idx_vs[jid]);
      if (idx_q < 0 || idx_q >= model.nq || idx_v < 0 || idx_v >= model.nv) {
        error = "invalid pinocchio index for joint " + name;
        return false;
      }
      q_index[static_cast<size_t>(i)] = idx_q;
      v_index[static_cast<size_t>(i)] = idx_v;
      if (jid < static_cast<pinocchio::JointIndex>(model.effortLimit.size()) &&
        std::isfinite(model.effortLimit[idx_v]) && model.effortLimit[idx_v] > 0.0)
      {
        effort_limit[static_cast<size_t>(i)] = model.effortLimit[idx_v];
      }
    }
    return true;
  }

  bool findToolFrame(std::string & error)
  {
    std::string prefix;
    const std::string & first = config.joint_names.front();
    const auto pos = first.rfind("joint1");
    if (pos != std::string::npos) {
      prefix = first.substr(0, pos);
    }
    const std::vector<std::string> candidates = {
      prefix + "tool0", prefix + "link7", "tool0", "link7"};
    for (const auto & name : candidates) {
      if (model.existFrame(name)) {
        tool_frame = model.getFrameId(name);
        return true;
      }
    }
    error = "pinocchio model has no tool0/link7 frame";
    return false;
  }

  bool fillModelState(const RobotSnapshot & snap, std::string & error)
  {
    if (!snap.valid) {
      error = "robot snapshot is not valid";
      return false;
    }
    q.setZero();
    v.setZero();
    for (int i = 0; i < kJointCount; ++i) {
      const double position = snap.position[static_cast<size_t>(i)];
      const double velocity = snap.velocity[static_cast<size_t>(i)];
      if (!std::isfinite(position) || !std::isfinite(velocity)) {
        error = "joint state is not finite";
        return false;
      }
      q[q_index[static_cast<size_t>(i)]] = position;
      v[v_index[static_cast<size_t>(i)]] = velocity;
    }
    return true;
  }

  bool evaluate(
    const RobotSnapshot & snap, const Command & command_in, CartesianImpedanceOutput & out,
    Eigen::Vector3d & held_position, Eigen::Matrix3d & held_rotation,
    std::array<double, kJointCount> & held_q, std::string & error)
  {
    out = CartesianImpedanceOutput{};
    if (!fillModelState(snap, error)) {
      return false;
    }

    // Pass q,v first. computeJointJacobians(model, data, q) runs a position-only
    // forward step and would drop the joint velocities needed for damping.
    pinocchio::forwardKinematics(model, data, q, v);
    pinocchio::computeJointJacobians(model, data);
    pinocchio::updateFramePlacements(model, data);

    const pinocchio::SE3 oMtcp = data.oMf[tool_frame] * tool_offset;
    Eigen::Vector3d p_des = command_in.p_des;
    Eigen::Matrix3d R_des = command_in.R_des;
    std::array<double, kJointCount> q_hold = command_in.q_hold;
    if (command_in.capture_hold) {
      p_des = oMtcp.translation();
      R_des = oMtcp.rotation();
      for (int i = 0; i < kJointCount; ++i) {
        q_hold[static_cast<size_t>(i)] = snap.position[static_cast<size_t>(i)];
      }
    }
    held_position = p_des;
    held_rotation = R_des;
    held_q = q_hold;

    const pinocchio::SE3 tcpMdes = oMtcp.actInv(pinocchio::SE3(R_des, p_des));
    const Eigen::Vector3d e_xyz = tcpMdes.translation();
    const Eigen::Vector3d e_rpy = pinocchio::log3(tcpMdes.rotation());
    const pinocchio::Motion v_tool =
      pinocchio::getFrameVelocity(model, data, tool_frame, pinocchio::LOCAL);
    const pinocchio::Motion v_tcp = tool_offset.actInv(v_tool);

    const Eigen::Vector3d e_xyz_used = clampSymmetric(e_xyz, config.max_linear_error);
    const Eigen::Vector3d e_rpy_used = clampSymmetric(e_rpy, config.max_angular_error);

    Eigen::Matrix<double, 6, 1> wrench;
    for (int i = 0; i < 3; ++i) {
      const double kp = command_in.stiffness[static_cast<size_t>(i)];
      const double dp = command_in.damping[static_cast<size_t>(i)];
      const double kr = command_in.stiffness[static_cast<size_t>(i + 3)];
      const double dr = command_in.damping[static_cast<size_t>(i + 3)];
      wrench[i] = kp * e_xyz_used[i] - dp * v_tcp.linear()[i];
      wrench[i + 3] = kr * e_rpy_used[i] - dr * v_tcp.angular()[i];
    }
    wrench.head<3>() = clampComponents(wrench.head<3>(), config.max_force);
    wrench.tail<3>() = clampComponents(wrench.tail<3>(), config.max_moment);

    pinocchio::Data::Matrix6x jacobian_tool(6, model.nv);
    jacobian_tool.setZero();
    pinocchio::getFrameJacobian(model, data, tool_frame, pinocchio::LOCAL, jacobian_tool);

    Eigen::Matrix<double, 6, kJointCount> jacobian;
    jacobian.setZero();
    for (int i = 0; i < kJointCount; ++i) {
      const Eigen::Matrix<double, 6, 1> column = jacobian_tool.col(v_index[static_cast<size_t>(i)]);
      const pinocchio::Motion tcp_motion = tool_offset.actInv(pinocchio::Motion(column));
      jacobian.block<3, 1>(0, i) = tcp_motion.linear();
      jacobian.block<3, 1>(3, i) = tcp_motion.angular();
    }

    Eigen::Matrix<double, kJointCount, 1> tau = jacobian.transpose() * wrench;

    Eigen::Matrix<double, kJointCount, 1> tau_null;
    for (int i = 0; i < kJointCount; ++i) {
      const double qd = snap.velocity[static_cast<size_t>(i)];
      const double q_error = snap.position[static_cast<size_t>(i)] - q_hold[static_cast<size_t>(i)];
      tau_null[i] = -command_in.nullspace_damping[static_cast<size_t>(i)] * qd -
        command_in.nullspace_stiffness[static_cast<size_t>(i)] * q_error;
    }
    Eigen::Matrix<double, 6, 6> jj = jacobian * jacobian.transpose();
    jj.diagonal().array() += kSingularDamping * kSingularDamping;
    const Eigen::Matrix<double, kJointCount, 6> jacobian_pinv =
      jacobian.transpose() * jj.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
    const Eigen::Matrix<double, kJointCount, kJointCount> nullspace =
      Eigen::Matrix<double, kJointCount, kJointCount>::Identity() - jacobian_pinv * jacobian;
    tau += nullspace * tau_null;

    if (!tau.allFinite() || !wrench.allFinite() || !e_xyz.allFinite() || !e_rpy.allFinite()) {
      error = "cartesian impedance produced a non-finite command";
      return false;
    }

    for (int i = 0; i < kPoseSize; ++i) {
      out.error[static_cast<size_t>(i)] = i < 3 ? e_xyz[i] : e_rpy[i - 3];
      out.wrench[static_cast<size_t>(i)] = wrench[i];
      out.stiffness[static_cast<size_t>(i)] = command_in.stiffness[static_cast<size_t>(i)];
      out.damping[static_cast<size_t>(i)] = command_in.damping[static_cast<size_t>(i)];
    }
    for (int i = 0; i < kJointCount; ++i) {
      const double limit = effort_limit[static_cast<size_t>(i)];
      tau[i] = std::clamp(tau[i], -limit, limit);
      out.torque[static_cast<size_t>(i)] = tau[i];
    }
    out.ok = true;
    return true;
  }

  void storeLatest(const CartesianImpedanceOutput & out)
  {
    std::lock_guard<std::mutex> lock(state_mutex);
    latest = out;
  }

  void log(const std::string & message)
  {
    if (log_fn) {
      log_fn(message);
    }
  }

  bool configureRealtime(std::string & warning)
  {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
      warning = std::string("mlockall failed: ") + std::strerror(errno);
    }
    sched_param param{};
    param.sched_priority = config.rt_priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
      const std::string msg = std::string("SCHED_FIFO failed: ") + std::strerror(errno);
      if (warning.empty()) {
        warning = msg;
      } else {
        warning += "; " + msg;
      }
      return false;
    }
    return true;
  }

  bool snapshotFresh(const RobotSnapshot & snap, std::string & error) const
  {
    if (!snap.valid || snap.stamp_ns <= 0) {
      error = "robot snapshot is not valid";
      return false;
    }
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch())
      .count();
    const int64_t age = now_ns - snap.stamp_ns;
    if (age < 0 || age > snapshot_timeout_ns) {
      error = "robot snapshot is stale";
      return false;
    }
    for (int i = 0; i < kJointCount; ++i) {
      if (std::abs(snap.velocity[static_cast<size_t>(i)]) > config.velocity_limit) {
        error = "joint velocity exceeded limit";
        return false;
      }
    }
    return true;
  }

  void sendZeros()
  {
    if (!send_fn) {
      return;
    }
    const std::array<double, kJointCount> zero{};
    send_fn(zero.data(), config.send_duration_s);
  }

  void loop()
  {
    std::string rt_warning;
    const bool rt_ok = configureRealtime(rt_warning);
    if (!rt_warning.empty()) {
      log(rt_warning);
    }
    if (!rt_ok) {
      log("cartesian impedance loop is running without SCHED_FIFO");
    }

    timespec next{};
    clock_gettime(CLOCK_MONOTONIC, &next);
    int consecutive_failures = 0;
    std::string fault;

    while (running.load(std::memory_order_relaxed)) {
      addDuration(next, period_ns);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr);
      if (!running.load(std::memory_order_relaxed)) {
        break;
      }

      const RobotSnapshot snap = snapshot_fn ? snapshot_fn() : RobotSnapshot{};
      std::string error;
      if (!snapshotFresh(snap, error)) {
        sendZeros();
        fault = error;
        ++consecutive_failures;
        if (consecutive_failures >= config.max_consecutive_failures) {
          break;
        }
        continue;
      }

      CartesianImpedanceOutput out;
      if (!evaluateAndCommit(snap, out, error)) {
        sendZeros();
        fault = error.empty() ? "cartesian impedance compute failed" : error;
        ++consecutive_failures;
        if (consecutive_failures >= config.max_consecutive_failures) {
          break;
        }
        continue;
      }
      if (!send_fn) {
        fault = "sendTorque callback is empty";
        break;
      }
      const ApiResult sent = send_fn(out.torque.data(), config.send_duration_s);
      if (!sent.ok) {
        ++consecutive_failures;
        if (consecutive_failures >= config.max_consecutive_failures) {
          fault = sent.message.empty() ? "sendTorque_rt failed repeatedly" : sent.message;
          break;
        }
        continue;
      }
      consecutive_failures = 0;
    }

    running.store(false, std::memory_order_relaxed);
    if (!fault.empty() && fault_fn) {
      fault_fn(fault);
    }
  }

  bool evaluateAndCommit(
    const RobotSnapshot & snap, CartesianImpedanceOutput & out, std::string & error)
  {
    Command command_copy;
    {
      std::lock_guard<std::mutex> lock(command_mutex);
      command_copy = command;
    }
    Eigen::Vector3d held_position;
    Eigen::Matrix3d held_rotation;
    std::array<double, kJointCount> held_q{};
    if (!evaluate(snap, command_copy, out, held_position, held_rotation, held_q, error)) {
      return false;
    }
    if (command_copy.capture_hold) {
      std::lock_guard<std::mutex> lock(command_mutex);
      if (command.capture_hold) {
        command.p_des = held_position;
        command.R_des = held_rotation;
        command.q_hold = held_q;
        command.capture_hold = false;
      }
    }
    storeLatest(out);
    return true;
  }
};

CartesianImpedanceController::CartesianImpedanceController()
: impl_(std::make_unique<Impl>())
{
}

CartesianImpedanceController::~CartesianImpedanceController()
{
  stop();
}

bool CartesianImpedanceController::load(
  const CartesianImpedanceConfig & config, std::string & error)
{
  stop();
  if (config.urdf_xml.empty()) {
    error = "cartesian_impedance.urdf_xml is empty";
    return false;
  }
  if (config.cycle_hz <= 0) {
    error = "cartesian_impedance.cycle_hz must be positive";
    return false;
  }
  if (config.send_duration_s <= 0.0) {
    error = "cartesian_impedance.send_duration must be positive";
    return false;
  }
  if (config.velocity_limit <= 0.0 || config.snapshot_timeout_s <= 0.0) {
    error = "cartesian impedance velocity and snapshot limits must be positive";
    return false;
  }
  if (config.max_linear_error <= 0.0 || config.max_angular_error <= 0.0) {
    error = "cartesian impedance error limits must be positive";
    return false;
  }
  if (config.max_consecutive_failures < 1) {
    error = "cartesian impedance max_consecutive_failures must be >= 1";
    return false;
  }
  if (!nonNegativeArray(config.stiffness.data(), kPoseSize, "stiffness", error) ||
    !nonNegativeArray(config.damping.data(), kPoseSize, "damping", error) ||
    !nonNegativeArray(config.nullspace_damping.data(), kJointCount, "nullspace_damping", error) ||
    !nonNegativeArray(
      config.nullspace_stiffness.data(), kJointCount, "nullspace_stiffness", error) ||
    !nonNegativeArray(config.max_force.data(), 3, "max_force", error) ||
    !nonNegativeArray(config.max_moment.data(), 3, "max_moment", error))
  {
    impl_->loaded = false;
    return false;
  }
  if (!finiteArray(config.tool_offset.data(), kPoseSize)) {
    error = "tool_offset must be finite";
    impl_->loaded = false;
    return false;
  }

  impl_->config = config;
  impl_->period_ns = 1000000000L / static_cast<long>(config.cycle_hz);
  impl_->snapshot_timeout_ns = static_cast<int64_t>(config.snapshot_timeout_s * 1.0e9);
  impl_->model = pinocchio::Model{};
  try {
    pinocchio::urdf::buildModelFromXML(config.urdf_xml, impl_->model);
  } catch (const std::exception & ex) {
    error = std::string("pinocchio URDF parse failed: ") + ex.what();
    impl_->loaded = false;
    return false;
  }
  if (!impl_->mapJoints(error) || !impl_->findToolFrame(error)) {
    impl_->loaded = false;
    return false;
  }

  const Eigen::Vector3d offset_rot(
    config.tool_offset[3], config.tool_offset[4], config.tool_offset[5]);
  impl_->tool_offset = pinocchio::SE3(
    pinocchio::exp3(offset_rot),
    Eigen::Vector3d(config.tool_offset[0], config.tool_offset[1], config.tool_offset[2]));
  impl_->data = pinocchio::Data(impl_->model);
  impl_->q = Eigen::VectorXd::Zero(impl_->model.nq);
  impl_->v = Eigen::VectorXd::Zero(impl_->model.nv);

  {
    std::lock_guard<std::mutex> lock(impl_->command_mutex);
    impl_->command = Impl::Command{};
    impl_->command.stiffness = config.stiffness;
    impl_->command.damping = config.damping;
    impl_->command.nullspace_damping = config.nullspace_damping;
    impl_->command.nullspace_stiffness = config.nullspace_stiffness;
  }
  {
    std::lock_guard<std::mutex> lock(impl_->state_mutex);
    impl_->latest = CartesianImpedanceOutput{};
  }
  impl_->loaded = true;
  return true;
}

bool CartesianImpedanceController::start(
  SnapshotFn snapshot, SendFn send, LogFn log, FaultFn fault, std::string & error)
{
  std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
  if (!impl_->loaded.load()) {
    error = "cartesian impedance model is not loaded";
    return false;
  }
  if (impl_->running.load()) {
    error = "cartesian impedance loop is already running";
    return false;
  }
  if (!snapshot || !send) {
    error = "cartesian impedance callbacks are missing";
    return false;
  }

  impl_->snapshot_fn = std::move(snapshot);
  impl_->send_fn = std::move(send);
  impl_->log_fn = std::move(log);
  impl_->fault_fn = std::move(fault);
  requestHold();

  const RobotSnapshot snap = impl_->snapshot_fn();
  CartesianImpedanceOutput out;
  if (!impl_->evaluateAndCommit(snap, out, error)) {
    {
      std::lock_guard<std::mutex> command_lock(impl_->command_mutex);
      impl_->command.capture_hold = false;
    }
    return false;
  }
  Eigen::Vector3d held_position;
  Eigen::Matrix3d held_rotation;
  {
    std::lock_guard<std::mutex> command_lock(impl_->command_mutex);
    held_position = impl_->command.p_des;
    held_rotation = impl_->command.R_des;
  }
  impl_->log("cartesian impedance holding " + formatPose(held_position, held_rotation));
  impl_->running = true;
  impl_->thread = std::thread(&Impl::loop, impl_.get());
  return true;
}

void CartesianImpedanceController::stop()
{
  if (!impl_) {
    return;
  }
  impl_->running = false;
  std::thread to_join;
  {
    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    if (impl_->thread.joinable() && impl_->thread.get_id() != std::this_thread::get_id()) {
      to_join = std::move(impl_->thread);
    }
  }
  if (to_join.joinable()) {
    to_join.join();
  }
}

bool CartesianImpedanceController::running() const
{
  return impl_ && impl_->running.load();
}

bool CartesianImpedanceController::loaded() const
{
  return impl_ && impl_->loaded.load();
}

bool CartesianImpedanceController::setGains(
  const std::array<double, kPoseSize> & stiffness, const std::array<double, kPoseSize> & damping,
  std::string & error)
{
  if (!impl_ || !impl_->loaded.load()) {
    error = "cartesian impedance model is not loaded";
    return false;
  }
  if (!nonNegativeArray(stiffness.data(), kPoseSize, "stiffness", error) ||
    !nonNegativeArray(damping.data(), kPoseSize, "damping", error))
  {
    return false;
  }
  std::lock_guard<std::mutex> lock(impl_->command_mutex);
  impl_->command.stiffness = stiffness;
  impl_->command.damping = damping;
  return true;
}

bool CartesianImpedanceController::setTargetPose(const double * pose, std::string & error)
{
  if (!impl_ || !impl_->loaded.load()) {
    error = "cartesian impedance model is not loaded";
    return false;
  }
  if (pose == nullptr) {
    error = "target pose is null";
    return false;
  }
  if (!finiteArray(pose, kPoseSize)) {
    error = "target pose must be finite";
    return false;
  }
  const Eigen::Vector3d rotation(pose[3], pose[4], pose[5]);
  const Eigen::Matrix3d R = pinocchio::exp3(rotation);
  const Eigen::Vector3d p(pose[0], pose[1], pose[2]);
  std::lock_guard<std::mutex> lock(impl_->command_mutex);
  impl_->command.p_des = p;
  impl_->command.R_des = R;
  impl_->command.capture_hold = false;
  return true;
}

void CartesianImpedanceController::requestHold()
{
  if (!impl_) {
    return;
  }
  std::lock_guard<std::mutex> lock(impl_->command_mutex);
  impl_->command.capture_hold = true;
}

bool CartesianImpedanceController::compute(
  const RobotSnapshot & snap, CartesianImpedanceOutput & out, std::string & error)
{
  if (!impl_ || !impl_->loaded.load()) {
    error = "cartesian impedance model is not loaded";
    return false;
  }
  return impl_->evaluateAndCommit(snap, out, error);
}

CartesianImpedanceOutput CartesianImpedanceController::latest() const
{
  if (!impl_) {
    return CartesianImpedanceOutput{};
  }
  std::lock_guard<std::mutex> lock(impl_->state_mutex);
  return impl_->latest;
}

}  // namespace diana_bringup
