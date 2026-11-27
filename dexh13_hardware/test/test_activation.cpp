#include <gtest/gtest.h>
#include <dexh13_hand/srv/set_control_mode.hpp>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <atomic>
#include <thread>

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {
class HandActivation : public ::testing::TestWithParam<std::string> {
 protected:
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader_{
      "hardware_interface", "hardware_interface::SystemInterface"};
  std::shared_ptr<hardware_interface::SystemInterface> system_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<dexh13_hand::srv::SetControlMode>::SharedPtr mode_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  std::atomic<bool> enabled_{false}, reject_mode_{false}, reject_enable_{false};
  std::atomic<unsigned> mode_calls_{0}, enables_{0}, disables_{0};
  hardware_interface::HardwareInfo info_;
  std::vector<std::string> claims_;
  rclcpp_lifecycle::State lifecycle_;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    const auto side = GetParam();
    driver_ = std::make_shared<rclcpp::Node>("fake_dexh13_" + side);
    const auto prefix = std::string("/") + driver_->get_name() + "/";
    mode_service_ = driver_->create_service<dexh13_hand::srv::SetControlMode>(
        prefix + "ros2_control/set_control_mode",
        [this](const dexh13_hand::srv::SetControlMode::Request::SharedPtr request,
               dexh13_hand::srv::SetControlMode::Response::SharedPtr response) {
          ++mode_calls_;
          // Reproduce the vendor SDK: even selecting position again fails
          // once motors are enabled. Do not make the fake service idempotent.
          response->success = !enabled_ && !reject_mode_ && request->mode == "position";
          response->message = response->success ? "position" : "设置控制模式 失败";
        });
    enable_service_ = driver_->create_service<std_srvs::srv::SetBool>(
        prefix + "enable_motor",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
               std_srvs::srv::SetBool::Response::SharedPtr response) {
          response->success = !request->data || !reject_enable_;
          if (!response->success) {
            response->message = "enable rejected";
            return;
          }
          enabled_ = request->data;
          if (request->data) ++enables_;
          else ++disables_;
        });
    info_.name = side + "_dexh13_test";
    info_.type = "system";
    info_.hardware_parameters = {{"kind", "hand"}, {"driver_node", "/" + std::string(driver_->get_name())},
                                 {"state_timeout", "5.0"}, {"command_timeout", "5.0"}};
    sensor_msgs::msg::JointState message;
    for (const auto &finger : {"index", "middle", "ring", "thumb"}) {
      for (int joint = 1; joint <= 4; ++joint) {
        hardware_interface::ComponentInfo component;
        component.name = side + "_" + finger + "_joint" + std::to_string(joint);
        hardware_interface::InterfaceInfo position;
        position.name = "position";
        component.state_interfaces.push_back(position);
        if (joint != 4 || std::string(finger) == "thumb") {
          component.command_interfaces.push_back(position);
          claims_.push_back(component.name + "/position");
        }
        info_.joints.push_back(component);
        message.name.push_back(component.name);
        message.position.push_back(.01 * message.position.size());
      }
    }
    states_ = driver_->create_publisher<sensor_msgs::msg::JointState>(
        prefix + "joint_states", rclcpp::SensorDataQoS());
    timer_ = driver_->create_wall_timer(std::chrono::milliseconds(10),
                                      [this, message] { states_->publish(message); });
    executor_.add_node(driver_);
    thread_ = std::thread([this] { executor_.spin(); });
    system_ = loader_.createSharedInstance("dexh13_hardware/Dexh13System");
    ASSERT_EQ(system_->on_init(info_), CallbackReturn::SUCCESS);
    ASSERT_EQ(system_->on_configure(lifecycle_), CallbackReturn::SUCCESS);
  }

  void TearDown() override {
    // Keep the fake services alive until the hardware has disabled motors.
    if (system_) {
      system_->on_deactivate(lifecycle_);
      system_->on_cleanup(lifecycle_);
      system_.reset();
    }
    executor_.cancel();
    if (thread_.joinable()) thread_.join();
    executor_.remove_node(driver_);
  }
};

TEST_P(HandActivation, StartsAndRestartsControllerWithoutSettingModeWhileEnabled) {
  ASSERT_EQ(system_->on_activate(lifecycle_), CallbackReturn::SUCCESS);
  ASSERT_TRUE(enabled_);
  ASSERT_EQ(mode_calls_, 1u);
  ASSERT_EQ(system_->prepare_command_mode_switch(claims_, {}), return_type::OK);
  ASSERT_EQ(system_->perform_command_mode_switch(claims_, {}), return_type::OK);
  EXPECT_TRUE(enabled_);
  EXPECT_EQ(mode_calls_, 1u);
  auto commands = system_->export_command_interfaces();
  ASSERT_EQ(commands.size(), 13u);
  ASSERT_EQ(system_->export_state_interfaces().size(), 16u);
  ASSERT_TRUE(commands.front().set_value(.4));

  ASSERT_EQ(system_->prepare_command_mode_switch({}, claims_), return_type::OK);
  ASSERT_EQ(system_->perform_command_mode_switch({}, claims_), return_type::OK);
  EXPECT_FALSE(enabled_);
  EXPECT_EQ(disables_, 1u);
  ASSERT_EQ(system_->prepare_command_mode_switch(claims_, {}), return_type::OK);
  ASSERT_EQ(system_->perform_command_mode_switch(claims_, {}), return_type::OK);
  EXPECT_TRUE(enabled_);
  EXPECT_EQ(mode_calls_, 1u);
  EXPECT_EQ(enables_, 3u);
  ASSERT_TRUE(commands.front().get_optional().has_value());
  EXPECT_DOUBLE_EQ(*commands.front().get_optional(), 0.0);
}

TEST_P(HandActivation, PropagatesInitialModeFailureWithoutEnabling) {
  reject_mode_ = true;
  EXPECT_EQ(system_->on_activate(lifecycle_), CallbackReturn::ERROR);
  EXPECT_FALSE(enabled_);
  EXPECT_EQ(enables_, 0u);
  EXPECT_EQ(mode_calls_, 1u);
}

TEST_P(HandActivation, PropagatesControllerEnableFailure) {
  ASSERT_EQ(system_->on_activate(lifecycle_), CallbackReturn::SUCCESS);
  reject_enable_ = true;
  EXPECT_EQ(system_->prepare_command_mode_switch(claims_, {}), return_type::ERROR);
  EXPECT_EQ(mode_calls_, 1u);
  EXPECT_EQ(system_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), return_type::ERROR);
}

INSTANTIATE_TEST_SUITE_P(BothHands, HandActivation, ::testing::Values("left", "right"));
}  // namespace
