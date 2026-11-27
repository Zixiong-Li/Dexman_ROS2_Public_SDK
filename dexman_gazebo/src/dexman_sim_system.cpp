#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <gz_ros2_control/gz_system_interface.hpp>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <cmath>
#include <mutex>

namespace dexman_gazebo {
namespace c = gz::sim::components;
class DexmanSimSystem : public gz_ros2_control::GazeboSimSystemInterface {
  gz::sim::EntityComponentManager *ecm_{nullptr};
  std::vector<gz::sim::Entity> entities_;
  std::vector<std::pair<int, gz::sim::Entity>> model_entities_;
  std::vector<std::string> names_;
  std::vector<double> position_, velocity_, effort_, position_command_, torque_command_, lower_,
      upper_, speed_, force_;
  std::vector<bool> actuated_;
  std::vector<int> qindexes_, vindexes_;
  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_;
  bool arm_{true};
  int64_t last_write_ns_{-1};
  std::string mode_{"position"};
  std::mutex state_mutex_;
  bool reset_components_{false};
  std::vector<hardware_interface::MimicJoint> mimics_;
  template <class Component>
  void set(gz::sim::Entity entity, double value) {
    auto component = ecm_->Component<Component>(entity);
    if (component)
      component->Data() = std::vector<double>{value};
    else
      ecm_->CreateComponent(entity, Component({value}));
  }

 public:
  bool initSim(rclcpp::Node::SharedPtr &node, std::map<std::string, gz::sim::Entity> &joints,
               const hardware_interface::HardwareInfo &info, gz::sim::EntityComponentManager &ecm,
               unsigned int) override {
    nh_ = node;
    ecm_ = &ecm;
    auto kind = info.hardware_parameters.find("kind");
    arm_ = kind == info.hardware_parameters.end() || kind->second == "arm";
    try {
      pinocchio::urdf::buildModelFromXML(info.original_xml, model_);
      data_ = std::make_unique<pinocchio::Data>(model_);
      q_ = pinocchio::neutral(model_);
      for (const auto &entry : joints)
        if (model_.existJointName(entry.first)) {
          const auto &joint = model_.joints[model_.getJointId(entry.first)];
          if (joint.nq() == 1) model_entities_.emplace_back(joint.idx_q(), entry.second);
          if (!ecm.Component<c::JointPosition>(entry.second))
            ecm.CreateComponent(entry.second, c::JointPosition());
        }
      for (const auto &joint : info.joints) {
        const auto found = joints.find(joint.name);
        if (found == joints.end()) throw std::runtime_error("Gazebo joint missing: " + joint.name);
        const auto entity = found->second;
        names_.push_back(joint.name);
        entities_.push_back(entity);
        actuated_.push_back(!joint.command_interfaces.empty());
        const auto &pj = model_.joints[model_.getJointId(joint.name)];
        qindexes_.push_back(pj.idx_q());
        vindexes_.push_back(pj.idx_v());
        lower_.push_back(model_.lowerPositionLimit[pj.idx_q()]);
        upper_.push_back(model_.upperPositionLimit[pj.idx_q()]);
        speed_.push_back(std::min(arm_ ? 0.5 : 1.0, model_.velocityLimit[pj.idx_v()]));
        force_.push_back(model_.effortLimit[pj.idx_v()]);
        double initial = 0;
        for (const auto &state : joint.state_interfaces)
          if (state.name == "position" && !state.initial_value.empty())
            initial = std::stod(state.initial_value);
        if (!std::isfinite(initial) || initial < lower_.back() || initial > upper_.back())
          throw std::runtime_error("invalid initial joint position: " + joint.name);
        position_.push_back(initial);
        velocity_.push_back(0);
        effort_.push_back(0);
        position_command_.push_back(initial);
        torque_command_.push_back(0);
        set<c::JointPositionReset>(entity, initial);
        if (!ecm.Component<c::JointVelocity>(entity))
          ecm.CreateComponent(entity, c::JointVelocity());
        if (!ecm.Component<c::JointTransmittedWrench>(entity))
          ecm.CreateComponent(entity, c::JointTransmittedWrench());
      }
      mimics_ = info.mimic_joints;
      for (const auto &mimic : mimics_)
        if (!std::isfinite(mimic.multiplier) || !std::isfinite(mimic.offset))
          throw std::runtime_error("nonfinite passive coupling");

      RCLCPP_INFO(node->get_logger(), "%s: %zu joints, %zu passive couplings", info.name.c_str(),
                  names_.size(), mimics_.size());
      return true;
    } catch (const std::exception &e) {
      RCLCPP_ERROR(node->get_logger(), "Simulation hardware: %s", e.what());
      return false;
    }
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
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
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for (size_t i = 0; i < names_.size(); ++i)
      if (actuated_[i]) {
        result.emplace_back(names_[i], "position", &position_command_[i]);
        if (arm_) result.emplace_back(names_[i], "effort", &torque_command_[i]);
      }
    return result;
  }
  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string> &start, const std::vector<std::string> &stop) override {
    std::string desired;
    size_t nstart = 0, nstop = 0;
    for (const auto &key : start)
      for (size_t i = 0; i < names_.size(); ++i)
        if (actuated_[i] && key.rfind(names_[i] + "/", 0) == 0) {
          auto type = key.substr(names_[i].size() + 1);
          if ((type != "position" && !(arm_ && type == "effort")) ||
              (!desired.empty() && desired != type))
            return hardware_interface::return_type::ERROR;
          desired = type;
          ++nstart;
        }
    for (const auto &key : stop)
      for (size_t i = 0; i < names_.size(); ++i)
        if (actuated_[i] && key.rfind(names_[i] + "/", 0) == 0) ++nstop;
    size_t count = std::count(actuated_.begin(), actuated_.end(), true);
    return ((nstart && nstart != count) || (nstop && nstop != count))
               ? hardware_interface::return_type::ERROR
               : hardware_interface::return_type::OK;
  }
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string> &start, const std::vector<std::string> &stop) override {
    bool relevant = false;
    std::string desired;
    for (const auto &key : stop)
      for (const auto &name : names_)
        if (key.rfind(name + "/", 0) == 0) relevant = true;
    for (const auto &key : start)
      for (const auto &name : names_)
        if (key.rfind(name + "/", 0) == 0) {
          relevant = true;
          desired = key.substr(name.size() + 1);
        }
    if (!relevant) return hardware_interface::return_type::OK;
    std::lock_guard<std::mutex> lock(state_mutex_);
    mode_ = desired.empty() ? "position" : desired;
    std::copy(position_.begin(), position_.end(), position_command_.begin());
    std::fill(torque_command_.begin(), torque_command_.end(), 0);
    // Switch callbacks may run on the manager's service thread. Gazebo's ECM
    // must only be changed by the physics thread in write().
    reset_components_ = true;
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return read_state();
  }

 private:
  hardware_interface::return_type read_state() {
    for (size_t i = 0; i < entities_.size(); ++i) {
      const auto q = ecm_->Component<c::JointPosition>(entities_[i]);
      if (q && !q->Data().empty()) position_[i] = q->Data()[0];
      const auto v = ecm_->Component<c::JointVelocity>(entities_[i]);
      if (v && !v->Data().empty()) velocity_[i] = v->Data()[0];
      const auto wrench = ecm_->Component<c::JointTransmittedWrench>(entities_[i]);
      const auto axis = ecm_->Component<c::JointAxis>(entities_[i]);
      if (wrench && axis) {
        const auto &torque = wrench->Data().torque();
        const auto &xyz = axis->Data().Xyz();
        effort_[i] = torque.x() * xyz.X() + torque.y() * xyz.Y() + torque.z() * xyz.Z();
      }
      if (!std::isfinite(position_[i]) || !std::isfinite(velocity_[i]))
        return hardware_interface::return_type::ERROR;
      // DART's solver can slightly penetrate a hand hard stop under arm motion.
      // Project sub-milliradian penetration for the ideal hand actuator model;
      // arms only remove floating-point roundoff. Retain larger violations.
      const double limit_roundoff = arm_ ? 1e-9 : 1e-3;
      if (position_[i] >= lower_[i] - limit_roundoff &&
          position_[i] <= upper_[i] + limit_roundoff)
        position_[i] = std::clamp(position_[i], lower_[i], upper_[i]);
    }
    return hardware_interface::return_type::OK;
  }
 public:
  hardware_interface::return_type write(const rclcpp::Time &time,
                                        const rclcpp::Duration &) override {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (reset_components_) {
      for (auto entity : entities_) {
        if (mode_ == "effort")
          ecm_->RemoveComponent<c::JointVelocityCmd>(entity);
        else
          ecm_->RemoveComponent<c::JointForceCmd>(entity);
      }
      reset_components_ = false;
    }
    const auto now_ns = time.nanoseconds();
    const double dt = last_write_ns_ < 0 ? 0.001 : (now_ns - last_write_ns_) * 1e-9;
    last_write_ns_ = now_ns;
    if (dt <= 0) return hardware_interface::return_type::OK;
    // The internal servo runs at the physics rate, independently of the ROS controller rate.
    if (read_state() != hardware_interface::return_type::OK)
      return hardware_interface::return_type::ERROR;
    if (mode_ == "effort" || !arm_) {
      for (const auto &entry : model_entities_) {
        auto q = ecm_->Component<c::JointPosition>(entry.second);
        if (q && !q->Data().empty()) q_[entry.first] = q->Data()[0];
      }
      pinocchio::computeGeneralizedGravity(model_, *data_, q_);
    }
    // Hold each hand joint against gravity as an ideal motor/tendon would.
    // Resetting position alone leaves gravity-driven accelerations in the solver
    // and gives the arm an incorrect load when fingers are bent.
    if (!arm_)
      for (size_t i = 0; i < names_.size(); ++i)
        set<c::JointForceCmd>(entities_[i], data_->g[vindexes_[i]]);
    for (size_t i = 0; i < names_.size(); ++i)
      if (actuated_[i]) {
        if (mode_ == "effort") {
          if (!std::isfinite(torque_command_[i])) return hardware_interface::return_type::ERROR;
          const double torque =
              std::clamp(torque_command_[i] + data_->g[vindexes_[i]], -force_[i], force_[i]);
          set<c::JointForceCmd>(entities_[i], torque);
        } else {
          if (!std::isfinite(position_command_[i])) return hardware_interface::return_type::ERROR;
          const double target = std::clamp(position_command_[i], lower_[i], upper_[i]);

          const double velocity = std::clamp(10 * (target - position_[i]), -speed_[i], speed_[i]);
          if (arm_)
            set<c::JointVelocityCmd>(entities_[i], velocity);
          else {
            // Ideal geared position actuator for the very small hand links. This
            // intentionally models motion, not motor or tendon/contact dynamics.
            const double step = std::clamp(target - position_[i], -speed_[i] * dt, speed_[i] * dt);
            set<c::JointPositionReset>(entities_[i], position_[i] + step);
            set<c::JointVelocityReset>(entities_[i], 0.0);
          }
        }
      }
    for (const auto &mimic : mimics_) {
      const size_t i = mimic.joint_index;
      const double target =
          std::clamp(position_[mimic.mimicked_joint_index] * mimic.multiplier + mimic.offset,
                     lower_[i], upper_[i]);
      // Ideal passive coupling: no independent actuator or tendon force model.
      set<c::JointPositionReset>(entities_[i], target);
      const double parent_velocity = velocity_[mimic.mimicked_joint_index] * mimic.multiplier;
      set<c::JointVelocityReset>(entities_[i], std::clamp(parent_velocity, -speed_[i], speed_[i]));
    }
    return hardware_interface::return_type::OK;
  }
};
}  // namespace dexman_gazebo
PLUGINLIB_EXPORT_CLASS(dexman_gazebo::DexmanSimSystem, gz_ros2_control::GazeboSimSystemInterface)
