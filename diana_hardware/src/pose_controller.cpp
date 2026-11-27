#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <Eigen/Cholesky>
#include <atomic>
#include <algorithm>
#include <cmath>

namespace diana_hardware {
class PoseController : public controller_interface::ControllerInterface {
  struct Target {
    pinocchio::SE3 pose = pinocchio::SE3::Identity();
    rclcpp::Time stamp;
    unsigned generation{0};
  };
  pinocchio::Model model_;
  std::unique_ptr<pinocchio::Data> data_;
  Eigen::VectorXd q_;
  Eigen::Matrix<double, 7, 1> reference_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_;
  std::vector<int> qindexes_, vindexes_;
  std::vector<size_t> state_indexes_, command_indexes_;
  std::vector<std::string> joints_;
  pinocchio::FrameIndex root_{0}, tip_{0};
  std::string root_name_, tip_name_;
  realtime_tools::RealtimeBuffer<Target> target_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr error_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>
      realtime_error_pub_;
  std::atomic<bool> active_{false};
  std::atomic<unsigned> generation_{0};
  double timeout_{0.5}, damping_{0.05}, gain_{2}, max_joint_velocity_{0.5};
  double max_linear_velocity_{0.05}, max_angular_velocity_{0.3};
  unsigned ticks_{0};

 public:
  controller_interface::CallbackReturn on_init() override {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("root_frame", "");
    auto_declare<std::string>("tip_frame", "");
    auto_declare<double>("command_timeout", 0.5);
    auto_declare<double>("damping", 0.05);
    auto_declare<double>("gain", 2.0);
    auto_declare<double>("max_joint_velocity", 0.5);
    auto_declare<double>("max_linear_velocity", 0.05);
    auto_declare<double>("max_angular_velocity", 0.3);
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto &name : joints_) config.names.push_back(name + "/position");
    return config;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return command_interface_configuration();
  }
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    try {
      joints_ = get_node()->get_parameter("joints").as_string_array();
      root_name_ = get_node()->get_parameter("root_frame").as_string();
      tip_name_ = get_node()->get_parameter("tip_frame").as_string();
      timeout_ = get_node()->get_parameter("command_timeout").as_double();
      damping_ = get_node()->get_parameter("damping").as_double();
      gain_ = get_node()->get_parameter("gain").as_double();
      max_joint_velocity_ = get_node()->get_parameter("max_joint_velocity").as_double();
      max_linear_velocity_ = get_node()->get_parameter("max_linear_velocity").as_double();
      max_angular_velocity_ = get_node()->get_parameter("max_angular_velocity").as_double();
      for (auto value : {timeout_, damping_, gain_, max_joint_velocity_, max_linear_velocity_,
                         max_angular_velocity_})
        if (!std::isfinite(value) || value <= 0)
          throw std::runtime_error("positive finite controller parameters required");
      if (joints_.size() != 7) throw std::runtime_error("seven joints required");
      model_ = pinocchio::Model();
      pinocchio::urdf::buildModelFromXML(get_robot_description(), model_);
      if (!model_.existFrame(root_name_) || !model_.existFrame(tip_name_))
        throw std::runtime_error("unknown root or tip frame");
      root_ = model_.getFrameId(root_name_);
      tip_ = model_.getFrameId(tip_name_);
      qindexes_.clear();
      vindexes_.clear();
      for (const auto &name : joints_) {
        if (!model_.existJointName(name))
          throw std::runtime_error("joint missing from model: " + name);
        const auto &joint = model_.joints[model_.getJointId(name)];
        if (joint.nq() != 1 || joint.nv() != 1) throw std::runtime_error("one DoF joints required");
        qindexes_.push_back(joint.idx_q());
        vindexes_.push_back(joint.idx_v());
      }
      data_ = std::make_unique<pinocchio::Data>(model_);
      q_ = pinocchio::neutral(model_);
      jacobian_.resize(6, model_.nv);
      tf_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
      listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
      error_pub_ = get_node()->create_publisher<geometry_msgs::msg::TwistStamped>("~/error", 1);
      realtime_error_pub_ =
          std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>(
              error_pub_);
      sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
          "~/target_pose", 1, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
            if (!active_) return;
            const unsigned generation = generation_.load();
            try {
              auto pose = *msg;
              const double age = (get_node()->now() - rclcpp::Time(pose.header.stamp)).seconds();
              if (pose.header.frame_id.empty() || age < -0.05 || age > timeout_)
                throw std::runtime_error("missing frame or expired target timestamp");
              if (pose.header.frame_id != root_name_)
                pose = tf_->transform(pose, root_name_, tf2::durationFromSec(0.05));
              Eigen::Quaterniond rotation(pose.pose.orientation.w, pose.pose.orientation.x,
                                          pose.pose.orientation.y, pose.pose.orientation.z);
              Eigen::Vector3d translation(pose.pose.position.x, pose.pose.position.y,
                                          pose.pose.position.z);
              if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1) > 1e-3 ||
                  !translation.allFinite())
                throw std::runtime_error("invalid pose");
              if (active_ && generation == generation_)
                target_.writeFromNonRT(
                    Target{pinocchio::SE3(rotation.normalized().toRotationMatrix(), translation),
                           rclcpp::Time(pose.header.stamp), generation});
            } catch (const std::exception &e) {
              RCLCPP_WARN(get_node()->get_logger(), "Pose rejected: %s", e.what());
            }
          });
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    ++generation_;
    state_indexes_.clear();
    command_indexes_.clear();
    for (const auto &name : joints_) {
      size_t s = 0, c = 0;
      while (s < state_interfaces_.size() && state_interfaces_[s].get_name() != name + "/position")
        ++s;
      while (c < command_interfaces_.size() &&
             command_interfaces_[c].get_name() != name + "/position")
        ++c;
      if (s == state_interfaces_.size() || c == command_interfaces_.size())
        return controller_interface::CallbackReturn::ERROR;
      state_indexes_.push_back(s);
      command_indexes_.push_back(c);
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      const double value = state_interfaces_[state_indexes_[i]].get_value();
      if (!std::isfinite(value)) return controller_interface::CallbackReturn::ERROR;
      q_[qindexes_[i]] = value;
      reference_[i] = value;
      (void)command_interfaces_[command_indexes_[i]].set_value(value);
    }
    pinocchio::framesForwardKinematics(model_, *data_, q_);
    target_.writeFromNonRT(Target{data_->oMf[root_].inverse() * data_->oMf[tip_], get_node()->now(),
                                  generation_.load()});
    active_ = true;
    ticks_ = 0;
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::return_type update(const rclcpp::Time &time,
                                           const rclcpp::Duration &period) override {
    const auto *target = target_.readFromRT();
    const double age = (time - target->stamp).seconds();
    if (target->generation != generation_ || age < 0 || age > timeout_)
      return controller_interface::return_type::OK;
    for (size_t i = 0; i < joints_.size(); ++i) {
      auto value = state_interfaces_[state_indexes_[i]].get_value();
      if (!std::isfinite(value)) return controller_interface::return_type::ERROR;
      q_[qindexes_[i]] = value;
    }
    pinocchio::computeJointJacobians(model_, *data_, q_);
    pinocchio::updateFramePlacements(model_, *data_);
    const auto current = data_->oMf[root_].inverse() * data_->oMf[tip_];
    Eigen::Matrix<double, 6, 1> error =
        pinocchio::log6(current.inverse() * target->pose).toVector();
    jacobian_.setZero();
    pinocchio::getFrameJacobian(model_, *data_, tip_, pinocchio::LOCAL, jacobian_);
    Eigen::Matrix<double, 6, 7> J;
    for (size_t i = 0; i < 7; ++i) J.col(i) = jacobian_.col(vindexes_[i]);
    Eigen::Matrix<double, 6, 1> velocity = gain_ * error;
    const double linear = velocity.head<3>().norm(), angular = velocity.tail<3>().norm();
    if (linear > max_linear_velocity_) velocity.head<3>() *= max_linear_velocity_ / linear;
    if (angular > max_angular_velocity_) velocity.tail<3>() *= max_angular_velocity_ / angular;
    const Eigen::Matrix<double, 6, 6> inverse =
        (J * J.transpose() + damping_ * damping_ * Eigen::Matrix<double, 6, 6>::Identity())
            .ldlt()
            .solve(Eigen::Matrix<double, 6, 6>::Identity());
    Eigen::Matrix<double, 7, 1> dq = J.transpose() * inverse * velocity;
    if (!dq.allFinite()) return controller_interface::return_type::ERROR;
    const double peak = dq.cwiseAbs().maxCoeff();
    if (peak > max_joint_velocity_) dq *= max_joint_velocity_ / peak;
    const double dt = std::clamp(period.seconds(), 0.0, 0.05);
    for (size_t i = 0; i < 7; ++i) {
      const int j = qindexes_[i];
      const double rate = std::min(max_joint_velocity_, model_.velocityLimit[vindexes_[i]]);
      const double value = std::clamp(
          std::clamp(reference_[i] + std::clamp(dq[i], -rate, rate) * dt, q_[j] - 0.1, q_[j] + 0.1),
          model_.lowerPositionLimit[j], model_.upperPositionLimit[j]);
      reference_[i] = value;
      (void)command_interfaces_[command_indexes_[i]].set_value(value);
    }
    if (++ticks_ % 10 == 0) {
      geometry_msgs::msg::TwistStamped msg;
      msg.header.stamp = time;
      msg.header.frame_id = tip_name_;
      msg.twist.linear.x = error[0];
      msg.twist.linear.y = error[1];
      msg.twist.linear.z = error[2];
      msg.twist.angular.x = error[3];
      msg.twist.angular.y = error[4];
      msg.twist.angular.z = error[5];
      realtime_error_pub_->try_publish(msg);
    }
    return controller_interface::return_type::OK;
  }
};
}  // namespace diana_hardware
PLUGINLIB_EXPORT_CLASS(diana_hardware::PoseController, controller_interface::ControllerInterface)
