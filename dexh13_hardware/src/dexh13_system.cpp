#include <diana_hardware/ros_topic_system.hpp>
#include <dexh13_hand/srv/set_control_mode.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <pluginlib/class_list_macros.hpp>
namespace dexh13_hardware {
class Dexh13System : public diana_hardware::RosTopicSystem {
 public:
  ~Dexh13System() override { shutdown(); }

 private:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  bool configure_device() override {
    publisher_ = node_->create_publisher<sensor_msgs::msg::JointState>(
        driver_ + "/ros2_control/joint_position_cmd", 1);
    return true;
  }
  bool start_device() override {
    auto mode = std::make_shared<dexh13_hand::srv::SetControlMode::Request>();
    mode->mode = "position";
    if (!call<dexh13_hand::srv::SetControlMode>("/ros2_control/set_control_mode", mode))
      return false;
    auto enable = std::make_shared<std_srvs::srv::SetBool::Request>();
    enable->data = true;
    return call<std_srvs::srv::SetBool>("/enable_motor", enable);
  }
  bool set_device_mode(const std::string &mode) override {
    if (!mode.empty() && mode != "position") return false;
    // Hardware activation has already selected position mode. The vendor SDK
    // rejects mode changes while enabled, so controller activation only needs
    // to enable motors (also covering reactivation after a controller stop).
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = mode == "position";
    return call<std_srvs::srv::SetBool>("/enable_motor", request);
  }
  void send_command(const std::string &, const std::vector<double> &values) override {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->now();
    msg.name = names_;
    msg.position = values;
    publisher_->publish(msg);
  }
  void stop_device() override {
    if (!node_) return;
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = false;
    call<std_srvs::srv::SetBool>("/enable_motor", req);
  }
};
}  // namespace dexh13_hardware
PLUGINLIB_EXPORT_CLASS(dexh13_hardware::Dexh13System, hardware_interface::SystemInterface)
