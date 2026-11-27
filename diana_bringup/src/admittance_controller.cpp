#include "pinocchio/fwd.hpp"

#include "diana_bringup/admittance_controller.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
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

#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/math/rpy.hpp"
#include "pinocchio/multibody/data.hpp"
#include "pinocchio/multibody/model.hpp"
#include "pinocchio/parsers/urdf.hpp"

namespace diana_bringup
{
namespace
{

constexpr double kGravity = 9.81;

void addDuration(timespec & ts, long period_ns)
{
  ts.tv_nsec += period_ns;
  while (ts.tv_nsec >= 1000000000L) {
    ts.tv_nsec -= 1000000000L;
    ts.tv_sec += 1;
  }
}

std::string formatVec(const double * values, int n)
{
  std::ostringstream oss;
  oss.setf(std::ios::fixed);
  oss.precision(4);
  oss << "[";
  for (int i = 0; i < n; ++i) {
    if (i != 0) {
      oss << ", ";
    }
    oss << values[i];
  }
  oss << "]";
  return oss.str();
}

}  // namespace

struct AdmittanceController::Impl
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AdmittanceConfig config{};
  pinocchio::Model model{};
  pinocchio::Data data{pinocchio::Model{}};
  std::array<int, kJointCount> q_index{};
  std::array<int, kJointCount> v_index{};
  std::array<double, kJointCount> effort_limit{
    235.0, 235.0, 111.0, 111.0, 54.0, 54.0, 54.0};
  std::array<double, 3> gravity_base{};
  Eigen::VectorXd q{};
  std::array<double, kJointCount> last_tau{};
  long period_ns{1000000L};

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
      error = "admittance joint_names must have 7 entries";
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

  void applyInstallGravity()
  {
    const Eigen::Matrix3d R = pinocchio::rpy::rpyToMatrix(
      config.install_rpy[0], config.install_rpy[1], config.install_rpy[2]);
    const Eigen::Vector3d g_base = R.transpose() * Eigen::Vector3d(0.0, 0.0, -kGravity);
    model.gravity.linear() = g_base;
    model.gravity.angular().setZero();
    gravity_base = {g_base.x(), g_base.y(), g_base.z()};
  }

  bool computeTorque(const RobotSnapshot & snap, std::array<double, kJointCount> & tau, std::string & error)
  {
    if (!snap.valid) {
      error = "robot snapshot is not valid";
      return false;
    }
    q.setZero();
    for (int i = 0; i < kJointCount; ++i) {
      const double vel = snap.velocity[static_cast<size_t>(i)];
      if (std::abs(vel) > config.velocity_limit) {
        error = "joint velocity exceeded limit";
        return false;
      }
      q[q_index[static_cast<size_t>(i)]] = snap.position[static_cast<size_t>(i)];
    }

    pinocchio::computeGeneralizedGravity(model, data, q);
    for (int i = 0; i < kJointCount; ++i) {
      const double g = data.g[v_index[static_cast<size_t>(i)]];
      const double damp = config.damping[static_cast<size_t>(i)];
      double cmd = config.torque_scale * g - damp * snap.velocity[static_cast<size_t>(i)];
      const double limit = effort_limit[static_cast<size_t>(i)];
      cmd = std::clamp(cmd, -limit, limit);
      tau[static_cast<size_t>(i)] = cmd;
    }
    last_tau = tau;
    return true;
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

  void log(const std::string & message)
  {
    if (log_fn) {
      log_fn(message);
    }
  }

  void loop()
  {
    std::string rt_warning;
    const bool rt_ok = configureRealtime(rt_warning);
    if (!rt_warning.empty()) {
      log(rt_warning);
    }
    if (!rt_ok) {
      log("admittance loop is running without SCHED_FIFO");
    }

    {
      const RobotSnapshot snap = snapshot_fn ? snapshot_fn() : RobotSnapshot{};
      std::array<double, kJointCount> tau{};
      std::string error;
      if (computeTorque(snap, tau, error)) {
        log("initial gravity torque " + formatVec(tau.data(), kJointCount));
      } else {
        log("initial gravity torque unavailable: " + error);
      }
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
      std::array<double, kJointCount> tau{};
      std::string error;
      if (!computeTorque(snap, tau, error)) {
        fault = error;
        break;
      }
      if (!send_fn) {
        fault = "sendTorque callback is empty";
        break;
      }
      const ApiResult sent = send_fn(tau.data(), config.send_duration_s);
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
};

AdmittanceController::AdmittanceController()
: impl_(std::make_unique<Impl>())
{
}

AdmittanceController::~AdmittanceController()
{
  stop();
}

bool AdmittanceController::load(const AdmittanceConfig & config, std::string & error)
{
  stop();
  if (config.urdf_xml.empty()) {
    error = "admittance.urdf_xml is empty";
    return false;
  }
  if (config.cycle_hz <= 0) {
    error = "admittance.cycle_hz must be positive";
    return false;
  }

  impl_->config = config;
  impl_->period_ns = 1000000000L / static_cast<long>(config.cycle_hz);
  impl_->model = pinocchio::Model{};
  try {
    pinocchio::urdf::buildModelFromXML(config.urdf_xml, impl_->model);
  } catch (const std::exception & ex) {
    error = std::string("pinocchio URDF parse failed: ") + ex.what();
    impl_->loaded = false;
    return false;
  }

  impl_->applyInstallGravity();
  if (!impl_->mapJoints(error)) {
    impl_->loaded = false;
    return false;
  }
  impl_->data = pinocchio::Data(impl_->model);
  impl_->q = Eigen::VectorXd::Zero(impl_->model.nq);
  impl_->loaded = true;
  return true;
}

bool AdmittanceController::start(
  SnapshotFn snapshot, SendFn send, LogFn log, FaultFn fault, std::string & error)
{
  std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
  if (!impl_->loaded.load()) {
    error = "admittance model is not loaded";
    return false;
  }
  if (impl_->running.load()) {
    error = "admittance loop is already running";
    return false;
  }
  if (!snapshot || !send) {
    error = "admittance callbacks are missing";
    return false;
  }
  impl_->snapshot_fn = std::move(snapshot);
  impl_->send_fn = std::move(send);
  impl_->log_fn = std::move(log);
  impl_->fault_fn = std::move(fault);
  impl_->running = true;
  impl_->thread = std::thread(&Impl::loop, impl_.get());
  return true;
}

void AdmittanceController::stop()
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

bool AdmittanceController::running() const
{
  return impl_ && impl_->running.load();
}

bool AdmittanceController::loaded() const
{
  return impl_ && impl_->loaded.load();
}

std::array<double, 3> AdmittanceController::gravityInBase() const
{
  return impl_ ? impl_->gravity_base : std::array<double, 3>{};
}

std::array<double, kJointCount> AdmittanceController::lastTorque() const
{
  return impl_ ? impl_->last_tau : std::array<double, kJointCount>{};
}

}  // namespace diana_bringup
