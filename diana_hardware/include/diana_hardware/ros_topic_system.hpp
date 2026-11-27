#pragma once
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace diana_hardware {
class RosTopicSystem : public hardware_interface::SystemInterface {
 public:
  ~RosTopicSystem() override;
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string> &, const std::vector<std::string> &) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string> &, const std::vector<std::string> &) override;

 protected:
  using Clock = std::chrono::steady_clock;
  virtual bool configure_device() = 0;
  virtual bool start_device() = 0;
  virtual bool set_device_mode(const std::string &) = 0;
  virtual void send_command(const std::string &, const std::vector<double> &) = 0;
  virtual void stop_device() = 0;
  template <class Service>
  bool call(const std::string &suffix, typename Service::Request::SharedPtr request) {
    auto client = node_->create_client<Service>(driver_ + suffix);
    if (!client->wait_for_service(std::chrono::seconds(3))) return false;
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(4)) != std::future_status::ready) {
      client->remove_pending_request(future);
      return false;
    }
    auto response = future.get();
    if (!response->success)
      RCLCPP_ERROR(node_->get_logger(), "%s: %s", suffix.c_str(), response->message.c_str());
    return response->success;
  }
  std::string param(const std::string &, const std::string &) const;
  std::shared_ptr<rclcpp::Node> node_;
  std::string driver_;
  std::vector<std::string> names_;
  std::vector<double> position_, velocity_, effort_, commands_, torque_commands_;
  std::vector<bool> actuated_;
  bool arm_{true};
  void shutdown();

 private:
  bool accept_state(const sensor_msgs::msg::JointState &);
  void exchange();

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_, safety_thread_;
  std::atomic<bool> running_{false}, stop_requested_{false};
  std::mutex send_mutex_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  std::vector<double> feedback_position_, feedback_velocity_, feedback_effort_, outgoing_;
  Clock::time_point feedback_time_{}, write_time_{};
  std::atomic<bool> active_{false}, fault_{false};
  bool have_state_{false};
  std::string mode_, pending_mode_;
  double state_timeout_{0.1}, command_timeout_{0.2}, rate_{100.0};
};
}  // namespace diana_hardware
