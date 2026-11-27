#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <atomic>
#include <cmath>

namespace diana_hardware {
class AdditionalTorqueController : public controller_interface::ControllerInterface {
  struct Target {
    std::vector<double> torque;
    rclcpp::Time stamp;
    unsigned generation{0};
  };
  realtime_tools::RealtimeBuffer<Target> target_;
  std::vector<std::string> joints_;
  std::vector<double> limits_;
  std::vector<size_t> indexes_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
  std::atomic<bool> active_{false};
  std::atomic<unsigned> generation_{0};
  double timeout_{0.2};

 public:
  controller_interface::CallbackReturn on_init() override {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::vector<double>>("torque_limits", std::vector<double>(7, 2.0));
    auto_declare<double>("command_timeout", 0.2);
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration config{
        controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto &j : joints_) config.names.push_back(j + "/effort");
    return config;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    limits_ = get_node()->get_parameter("torque_limits").as_double_array();
    timeout_ = get_node()->get_parameter("command_timeout").as_double();
    if (joints_.size() != 7 || limits_.size() != 7 || !std::isfinite(timeout_) || timeout_ <= 0)
      return controller_interface::CallbackReturn::ERROR;
    for (auto v : limits_)
      if (!std::isfinite(v) || v <= 0) return controller_interface::CallbackReturn::ERROR;
    sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
        "~/commands", 1, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          if (!active_ || msg->data.size() != joints_.size()) return;
          const unsigned generation = generation_.load();
          for (size_t i = 0; i < msg->data.size(); ++i)
            if (!std::isfinite(msg->data[i]) || std::abs(msg->data[i]) > limits_[i]) return;
          if (active_ && generation == generation_)
            target_.writeFromNonRT(Target{msg->data, get_node()->now(), generation});
        });
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    ++generation_;
    indexes_.clear();
    for (const auto &name : joints_) {
      size_t i = 0;
      while (i < command_interfaces_.size() &&
             command_interfaces_[i].get_name() != name + "/effort")
        ++i;
      if (i == command_interfaces_.size()) return controller_interface::CallbackReturn::ERROR;
      indexes_.push_back(i);
    }
    target_.writeFromNonRT(
        Target{std::vector<double>(7, 0), get_node()->now(), generation_.load()});
    active_ = true;
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    for (auto i : indexes_) (void)command_interfaces_[i].set_value(0.0);
    return controller_interface::CallbackReturn::SUCCESS;
  }
  controller_interface::return_type update(const rclcpp::Time &time,
                                           const rclcpp::Duration &) override {
    const auto *goal = target_.readFromRT();
    const double age = (time - goal->stamp).seconds();
    const bool stale = goal->generation != generation_ || age < 0 || age > timeout_;
    for (size_t i = 0; i < indexes_.size(); ++i)
      (void)command_interfaces_[indexes_[i]].set_value(stale ? 0 : goal->torque[i]);
    // ERROR deactivates this controller and releases the effort interfaces.
    return stale ? controller_interface::return_type::ERROR : controller_interface::return_type::OK;
  }
};
}  // namespace diana_hardware
PLUGINLIB_EXPORT_CLASS(diana_hardware::AdditionalTorqueController,
                       controller_interface::ControllerInterface)
