#include "diana_hardware/ros_topic_system.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace diana_hardware {
RosTopicSystem::~RosTopicSystem() { shutdown(); }
void RosTopicSystem::shutdown() {
  active_ = false;
  running_ = false;
  stop_requested_ = false;
  if (safety_thread_.joinable()) safety_thread_.join();
  if (timer_) timer_->cancel();
  executor_.cancel();
  if (thread_.joinable()) thread_.join();
  if (node_) executor_.remove_node(node_);
  timer_.reset();
  subscription_.reset();
  node_.reset();
}
std::string RosTopicSystem::param(const std::string &key, const std::string &fallback) const {
  auto it = info_.hardware_parameters.find(key);
  return it == info_.hardware_parameters.end() ? fallback : it->second;
}
hardware_interface::CallbackReturn RosTopicSystem::on_init(
    const hardware_interface::HardwareInfo &info) {
  if (SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;
  arm_ = param("kind", "arm") == "arm";
  driver_ = param("driver_node", "");
  try {
    state_timeout_ = std::stod(param("state_timeout", arm_ ? "0.1" : "0.5"));
    command_timeout_ = std::stod(param("command_timeout", "0.2"));
    rate_ = std::stod(param("command_rate", arm_ ? "100" : "30"));
  } catch (...) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (driver_.empty() || !std::isfinite(rate_) || rate_ <= 0 || !std::isfinite(state_timeout_) ||
      state_timeout_ <= 0 || !std::isfinite(command_timeout_) || command_timeout_ <= 0)
    return hardware_interface::CallbackReturn::ERROR;
  for (const auto &joint : info.joints) {
    names_.push_back(joint.name);
    actuated_.push_back(!joint.command_interfaces.empty());
    std::vector<std::string> command_names, state_names;
    for (const auto &interface : joint.command_interfaces) command_names.push_back(interface.name);
    for (const auto &interface : joint.state_interfaces) state_names.push_back(interface.name);
    std::sort(command_names.begin(), command_names.end());
    std::sort(state_names.begin(), state_names.end());
    if (arm_ && (command_names != std::vector<std::string>{"effort", "position"} ||
                 state_names != std::vector<std::string>{"effort", "position", "velocity"}))
      return hardware_interface::CallbackReturn::ERROR;
    if (!arm_ &&
        (state_names != std::vector<std::string>{"position"} ||
         (!command_names.empty() && command_names != std::vector<std::string>{"position"})))
      return hardware_interface::CallbackReturn::ERROR;
  }
  if ((arm_ && names_.size() != 7) ||
      (!arm_ &&
       (names_.size() != 16 || std::count(actuated_.begin(), actuated_.end(), true) != 13)))
    return hardware_interface::CallbackReturn::ERROR;
  position_.assign(names_.size(), std::numeric_limits<double>::quiet_NaN());
  velocity_.assign(names_.size(), 0);
  effort_.assign(names_.size(), 0);
  commands_ = position_;
  torque_commands_.assign(names_.size(), 0.0);
  outgoing_ = position_;
  feedback_position_ = position_;
  feedback_velocity_ = velocity_;
  feedback_effort_ = effort_;
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RosTopicSystem::on_configure(const rclcpp_lifecycle::State &) {
  shutdown();
  node_ = std::make_shared<rclcpp::Node>(info_.name + "_bridge");
  have_state_ = false;
  fault_ = false;
  mode_.clear();
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      driver_ + "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { accept_state(*msg); });
  if (!configure_device()) return hardware_interface::CallbackReturn::ERROR;
  executor_.add_node(node_);
  thread_ = std::thread([this] { executor_.spin(); });
  running_ = true;
  safety_thread_ = std::thread([this] {
    while (running_) {
      if (stop_requested_.exchange(false)) {
        std::lock_guard<std::mutex> send_lock(send_mutex_);
        stop_device();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });
  timer_ = node_->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::duration<double>(1.0 / rate_)),
                                    [this] { exchange(); });
  return hardware_interface::CallbackReturn::SUCCESS;
}
bool RosTopicSystem::accept_state(const sensor_msgs::msg::JointState &msg) {
  if (msg.name.size() != msg.position.size()) return false;
  std::unordered_map<std::string, size_t> index;
  for (size_t i = 0; i < msg.name.size(); ++i)
    if (!index.emplace(msg.name[i], i).second) return false;
  std::vector<double> q(names_.size()), v(names_.size(), 0), e(names_.size(), 0);
  for (size_t i = 0; i < names_.size(); ++i) {
    auto it = index.find(names_[i]);
    if (it == index.end()) return false;
    const auto j = it->second;
    q[i] = msg.position[j];
    if (arm_ && (j >= msg.velocity.size() || j >= msg.effort.size())) return false;
    if (j < msg.velocity.size()) v[i] = msg.velocity[j];
    if (j < msg.effort.size()) e[i] = msg.effort[j];
    if (!std::isfinite(q[i]) || !std::isfinite(v[i]) || !std::isfinite(e[i])) return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  feedback_position_ = q;
  feedback_velocity_ = v;
  feedback_effort_ = e;
  feedback_time_ = Clock::now();
  have_state_ = true;
  return true;
}
hardware_interface::CallbackReturn RosTopicSystem::on_activate(const rclcpp_lifecycle::State &) {
  const auto deadline = Clock::now() + std::chrono::seconds(10);
  bool ready = false;
  while (rclcpp::ok() && Clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ready = have_state_ &&
              std::chrono::duration<double>(Clock::now() - feedback_time_).count() < state_timeout_;
    }
    if (ready) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!ready || !start_device()) {
    stop_device();
    return hardware_interface::CallbackReturn::ERROR;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::chrono::duration<double>(Clock::now() - feedback_time_).count() > state_timeout_) {
      fault_ = true;
      stop_requested_ = true;
      return hardware_interface::CallbackReturn::ERROR;
    }
    std::copy(feedback_position_.begin(), feedback_position_.end(), position_.begin());
    std::copy(feedback_velocity_.begin(), feedback_velocity_.end(), velocity_.begin());
    std::copy(feedback_effort_.begin(), feedback_effort_.end(), effort_.begin());
    std::copy(position_.begin(), position_.end(), commands_.begin());
    std::fill(torque_commands_.begin(), torque_commands_.end(), 0.0);
    outgoing_ = position_;
    mode_.clear();
    write_time_ = Clock::now();
  }
  fault_ = false;
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RosTopicSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = false;
  std::lock_guard<std::mutex> send_lock(send_mutex_);
  stop_device();
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RosTopicSystem::on_cleanup(const rclcpp_lifecycle::State &) {
  active_ = false;
  {
    std::lock_guard<std::mutex> send_lock(send_mutex_);
    stop_device();
  }
  shutdown();
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RosTopicSystem::on_error(const rclcpp_lifecycle::State &) {
  active_ = false;
  std::lock_guard<std::mutex> send_lock(send_mutex_);
  stop_device();
  return hardware_interface::CallbackReturn::SUCCESS;
}
std::vector<hardware_interface::StateInterface> RosTopicSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < names_.size(); ++i) {
    result.emplace_back(names_[i], "position", &position_[i]);
    if (arm_) {
      result.emplace_back(names_[i], "velocity", &velocity_[i]);
      result.emplace_back(names_[i], "effort", &effort_[i]);
    }
  }
  return result;
}
std::vector<hardware_interface::CommandInterface> RosTopicSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < names_.size(); ++i)
    if (actuated_[i]) {
      result.emplace_back(names_[i], "position", &commands_[i]);
      if (arm_) result.emplace_back(names_[i], "effort", &torque_commands_[i]);
    }
  return result;
}
hardware_interface::return_type RosTopicSystem::read(const rclcpp::Time &,
                                                     const rclcpp::Duration &) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (have_state_) {
    std::copy(feedback_position_.begin(), feedback_position_.end(), position_.begin());
    std::copy(feedback_velocity_.begin(), feedback_velocity_.end(), velocity_.begin());
    std::copy(feedback_effort_.begin(), feedback_effort_.end(), effort_.begin());
  }
  return fault_ ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
}
hardware_interface::return_type RosTopicSystem::write(const rclcpp::Time &,
                                                      const rclcpp::Duration &) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (fault_) return hardware_interface::return_type::ERROR;
  if (active_ && !mode_.empty()) {
    const auto &source = mode_ == "effort" ? torque_commands_ : commands_;
    for (size_t i = 0; i < source.size(); ++i)
      if (actuated_[i] && !std::isfinite(source[i])) {
        fault_ = true;
        active_ = false;
        stop_requested_ = true;
        return hardware_interface::return_type::ERROR;
      }
    outgoing_ = source;
    write_time_ = Clock::now();
  }
  return hardware_interface::return_type::OK;
}
void RosTopicSystem::exchange() {
  std::unique_lock<std::mutex> send_lock(send_mutex_, std::try_to_lock);
  if (!send_lock.owns_lock() || !active_) return;
  std::vector<double> output;
  std::string mode;
  bool stale;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    stale = fault_ || !have_state_ ||
            std::chrono::duration<double>(now - feedback_time_).count() > state_timeout_ ||
            (!mode_.empty() &&
             std::chrono::duration<double>(now - write_time_).count() > command_timeout_);
    output = outgoing_;
    mode = mode_;
    if (!arm_)
      for (size_t i = 0; i < output.size(); ++i)
        if (!actuated_[i]) output[i] = feedback_position_[i];
  }
  if (stale) {
    fault_ = true;
    active_ = false;
    stop_requested_ = true;
    RCLCPP_ERROR(node_->get_logger(),
                 "Feedback or command timeout: stopping %s; explicit reactivation required",
                 driver_.c_str());
    // Do not wait for services on this executor's callback thread.
    return;
  }
  if (!mode.empty()) send_command(mode, output);
}
hardware_interface::return_type RosTopicSystem::prepare_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &stop) {
  std::string desired;
  size_t starts = 0, stops = 0;
  for (const auto &name : start)
    for (size_t i = 0; i < names_.size(); ++i)
      if (actuated_[i] && name.rfind(names_[i] + "/", 0) == 0) {
        auto type = name.substr(names_[i].size() + 1);
        if ((type != "position" && !(arm_ && type == "effort")) ||
            (!desired.empty() && desired != type))
          return hardware_interface::return_type::ERROR;
        desired = type;
        ++starts;
      }
  for (const auto &name : stop)
    for (size_t i = 0; i < names_.size(); ++i)
      if (actuated_[i] && (name == names_[i] + "/position" || name == names_[i] + "/effort"))
        ++stops;
  const auto count = static_cast<size_t>(std::count(actuated_.begin(), actuated_.end(), true));
  if ((starts && starts != count) || (stops && stops != count) ||
      (starts && !mode_.empty() && stops != count))
    return hardware_interface::return_type::ERROR;
  if (!starts && !stops) return hardware_interface::return_type::OK;
  active_ = false;
  std::lock_guard<std::mutex> send_lock(send_mutex_);
  if (!set_device_mode(desired)) {
    fault_ = true;
    stop_requested_ = true;
    return hardware_interface::return_type::ERROR;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  pending_mode_ = desired;
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type RosTopicSystem::perform_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &stop) {
  bool ours = false;
  for (const auto &key : start)
    for (const auto &name : names_)
      if (key.rfind(name + "/", 0) == 0) ours = true;
  for (const auto &key : stop)
    for (const auto &name : names_)
      if (key.rfind(name + "/", 0) == 0) ours = true;
  if (!ours) return hardware_interface::return_type::OK;
  std::lock_guard<std::mutex> lock(mutex_);
  mode_ = pending_mode_;
  // Keep the storage addresses exported to resource_manager stable across switches.
  std::fill(torque_commands_.begin(), torque_commands_.end(), 0.0);
  std::copy(feedback_position_.begin(), feedback_position_.end(), commands_.begin());
  outgoing_ = mode_ == "effort" ? torque_commands_ : commands_;
  write_time_ = Clock::now();
  active_ = !fault_;
  return fault_ ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
}
}  // namespace diana_hardware
