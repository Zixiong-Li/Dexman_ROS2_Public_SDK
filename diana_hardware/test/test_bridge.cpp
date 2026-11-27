#include <gtest/gtest.h>
#include <diana_hardware/ros_topic_system.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
namespace {
class FakeSystem : public diana_hardware::RosTopicSystem {
 public:
  ~FakeSystem() override { shutdown(); }
  std::atomic<unsigned> stops{0}, sends{0};
  std::mutex captured_mutex;
  std::vector<double> captured;
  std::string captured_mode;

 private:
  bool configure_device() override { return true; }
  bool start_device() override { return true; }
  bool set_device_mode(const std::string &) override { return true; }
  void send_command(const std::string &mode, const std::vector<double> &value) override {
    std::lock_guard<std::mutex> lock(captured_mutex);
    captured = value;
    captured_mode = mode;
    ++sends;
  }
  void stop_device() override { ++stops; }
};

hardware_interface::HardwareInfo info(bool arm) {
  hardware_interface::HardwareInfo result;
  result.name = arm ? "test_arm" : "test_hand";
  result.type = "system";
  result.hardware_parameters = {{"kind", arm ? "arm" : "hand"},
                                {"driver_node", "/fake_driver"},
                                {"state_timeout", "0.15"},
                                {"command_timeout", "0.15"}};
  for (int i = 0; i < (arm ? 7 : 16); ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = "joint" + std::to_string(i);
    hardware_interface::InterfaceInfo position;
    position.name = "position";
    joint.state_interfaces.push_back(position);
    if (arm || i < 13) joint.command_interfaces.push_back(position);
    if (arm) {
      hardware_interface::InterfaceInfo effort;
      effort.name = "effort";
      hardware_interface::InterfaceInfo velocity;
      velocity.name = "velocity";
      joint.command_interfaces.push_back(effort);
      joint.state_interfaces.push_back(velocity);
      joint.state_interfaces.push_back(effort);
    }
    result.joints.push_back(joint);
  }
  return result;
}
class Bridge : public ::testing::Test {
 protected:
  FakeSystem system;
  rclcpp::Node::SharedPtr publisher_node;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
  std::thread emitter;
  std::atomic<bool> run{false}, emit{true};
  std::mutex message_mutex;
  sensor_msgs::msg::JointState message;
  rclcpp_lifecycle::State lifecycle;
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void initialize(bool arm = true) {
    ASSERT_EQ(system.on_init(info(arm)), CallbackReturn::SUCCESS);
    publisher_node = std::make_shared<rclcpp::Node>("fake_state_source");
    publisher = publisher_node->create_publisher<sensor_msgs::msg::JointState>(
        "/fake_driver/joint_states", rclcpp::SensorDataQoS());
    for (int i = (arm ? 6 : 15); i >= 0; --i) {  // Intentionally reverse incoming names.
      message.name.push_back("joint" + std::to_string(i));
      message.position.push_back(0.01 * i);
      if (arm) {
        message.velocity.push_back(i * 0.02);
        message.effort.push_back(i * 0.03);
      }
    }
    ASSERT_EQ(system.on_configure(lifecycle), CallbackReturn::SUCCESS);
    run = true;
    emitter = std::thread([this] {
      while (run) {
        if (emit) {
          std::lock_guard<std::mutex> lock(message_mutex);
          publisher->publish(message);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
    ASSERT_EQ(system.on_activate(lifecycle), CallbackReturn::SUCCESS);
  }
  void TearDown() override {
    run = false;
    if (emitter.joinable()) emitter.join();
    system.on_deactivate(lifecycle);
    system.on_cleanup(lifecycle);
  }
  std::vector<std::string> claims(const std::string &type, int count = 7) {
    std::vector<std::string> result;
    for (int i = 0; i < count; ++i) result.push_back("joint" + std::to_string(i) + "/" + type);
    return result;
  }
  void switch_to(const std::string &next, const std::string &old = "", int count = 7) {
    auto start = next.empty() ? std::vector<std::string>{} : claims(next, count);
    auto stop = old.empty() ? std::vector<std::string>{} : claims(old, count);
    ASSERT_EQ(system.prepare_command_mode_switch(start, stop), return_type::OK);
    ASSERT_EQ(system.perform_command_mode_switch(start, stop), return_type::OK);
  }
  void cycle(unsigned count = 5) {
    for (unsigned i = 0; i < count; ++i) {
      system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
      system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
};
TEST_F(Bridge, MapsFeedbackByNameAndReseedsOnSwitch) {
  initialize();
  auto states = system.export_state_interfaces();
  auto commands = system.export_command_interfaces();
  switch_to("position");
  cycle();
  for (int i = 0; i < 7; ++i) {
    EXPECT_DOUBLE_EQ(states[i * 3].get_value(), .01 * i);
    EXPECT_DOUBLE_EQ(commands[i * 2].get_value(), .01 * i);
  }
  switch_to("effort", "position");
  for (int i = 0; i < 7; ++i) {
    EXPECT_DOUBLE_EQ(commands[i * 2 + 1].get_value(), 0);
    commands[i * 2 + 1].set_value(.5);
  }
  cycle();
  {
    std::lock_guard<std::mutex> lock(system.captured_mutex);
    ASSERT_EQ(system.captured.size(), 7u);
    EXPECT_EQ(system.captured_mode, "effort");
    for (double v : system.captured) EXPECT_DOUBLE_EQ(v, .5);
  }
  switch_to("position", "effort");
  for (int i = 0; i < 7; ++i) {
    EXPECT_DOUBLE_EQ(commands[i * 2].get_value(), .01 * i);
    EXPECT_DOUBLE_EQ(commands[i * 2 + 1].get_value(), 0);
  }
}
TEST_F(Bridge, RejectsPartialMixedAndAlreadyClaimedModes) {
  initialize();
  EXPECT_EQ(system.prepare_command_mode_switch(claims("position", 6), {}), return_type::ERROR);
  auto mixed = claims("position");
  mixed.back() = "joint6/effort";
  EXPECT_EQ(system.prepare_command_mode_switch(mixed, {}), return_type::ERROR);
  switch_to("position");
  EXPECT_EQ(system.prepare_command_mode_switch(claims("effort"), {}), return_type::ERROR);
}
TEST_F(Bridge, InvalidFeedbackDoesNotRenewWatchdog) {
  initialize();
  switch_to("position");
  {
    std::lock_guard<std::mutex> lock(message_mutex);
    message.name.back() = message.name.front();
  }
  cycle(25);
  EXPECT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), return_type::ERROR);
  EXPECT_GE(system.stops.load(), 1u);
}
TEST_F(Bridge, NonfiniteCommandStopsAndDoesNotPublish) {
  initialize();
  switch_to("position");
  auto commands = system.export_command_interfaces();
  commands.front().set_value(std::nan(""));
  EXPECT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), return_type::ERROR);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  EXPECT_GE(system.stops.load(), 1u);
}
TEST_F(Bridge, HandExportsThirteenCommandsAndForwardsPassiveFeedback) {
  initialize(false);
  auto commands = system.export_command_interfaces();
  EXPECT_EQ(commands.size(), 13u);
  EXPECT_EQ(system.export_state_interfaces().size(), 16u);
  switch_to("position", "", 13);
  for (auto &command : commands) command.set_value(.25);
  cycle();
  std::lock_guard<std::mutex> lock(system.captured_mutex);
  ASSERT_EQ(system.captured.size(), 16u);
  for (int i = 0; i < 16; ++i) EXPECT_DOUBLE_EQ(system.captured[i], i < 13 ? .25 : .01 * i);
}
TEST_F(Bridge, WriteWatchdogStopsEvenWithFreshFeedback) {
  initialize();
  switch_to("position");
  cycle(2);
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  EXPECT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), return_type::ERROR);
  EXPECT_GE(system.stops.load(), 1u);
}
}  // namespace
