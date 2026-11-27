#include "diana_hardware/ros_topic_system.hpp"
#include <diana_msgs/msg/servo_j.hpp>
#include <diana_msgs/msg/torque_command.hpp>
#include <diana_msgs/srv/set_control_mode.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <pluginlib/class_list_macros.hpp>
namespace diana_hardware {
class DianaSystem : public RosTopicSystem {
 public:
  ~DianaSystem() override { shutdown(); }

 private:
  rclcpp::Publisher<diana_msgs::msg::ServoJ>::SharedPtr position_pub_;
  rclcpp::Publisher<diana_msgs::msg::TorqueCommand>::SharedPtr torque_pub_;
  bool trigger(const std::string& suffix) {
    return call<std_srvs::srv::Trigger>(suffix,
                                        std::make_shared<std_srvs::srv::Trigger::Request>());
  }
  bool receiver(bool enable) {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = enable;
    return call<std_srvs::srv::SetBool>("/ros2_control/enable_torque_receiver", req);
  }
  bool configure_device() override {
    position_pub_ =
        node_->create_publisher<diana_msgs::msg::ServoJ>(driver_ + "/ros2_control/servo_j", 1);
    torque_pub_ = node_->create_publisher<diana_msgs::msg::TorqueCommand>(
        driver_ + "/ros2_control/torque", 1);
    return true;
  }
  bool start_device() override {
    if (!trigger("/release_brake")) return false;
    // releaseBrake already includes the SDK-required two-second settling delay.
    return set_device_mode("position");
  }
  bool set_device_mode(const std::string& mode) override {
    if (!trigger("/stop") || !receiver(false)) return false;
    if (mode.empty()) return true;
    auto req = std::make_shared<diana_msgs::srv::SetControlMode::Request>();
    req->mode_name = mode == "effort" ? "joint_impedance" : "position";
    if (!call<diana_msgs::srv::SetControlMode>("/ros2_control/set_control_mode", req)) return false;
    return mode != "effort" || receiver(true);
  }
  void send_command(const std::string& mode, const std::vector<double>& values) override {
    if (mode == "position") {
      diana_msgs::msg::ServoJ msg;
      msg.positions = values;
      msg.min_interval = 0.001;
      position_pub_->publish(msg);
    } else {
      diana_msgs::msg::TorqueCommand msg;
      msg.header.stamp = node_->now();
      std::copy(values.begin(), values.end(), msg.torque.begin());
      msg.duration = 0.05;
      torque_pub_->publish(msg);
    }
  }
  void stop_device() override {
    if (node_) {
      trigger("/stop");
      receiver(false);
    }
  }
};
}  // namespace diana_hardware
PLUGINLIB_EXPORT_CLASS(diana_hardware::DianaSystem, hardware_interface::SystemInterface)
