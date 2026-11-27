#include "qrby_hand/hand_protocol.hpp"
#include "qrby_hand/serial_port.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "qrby_hand/msg/hand_command.hpp"
#include "qrby_hand/msg/tactile.hpp"
#include "qrby_hand/srv/set_force_control.hpp"

namespace qrby_hand
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

const std::array<const char *, kMotorCount> kMotorSuffix{
  "thumb_rotate", "thumb_bend", "index_bend", "middle_bend", "ring_bend", "pinky_bend"};

// URDF coupling: one motor drives one or two revolute joints.
const std::array<std::array<int, 2>, kMotorCount> kMotorToUrdf{{
  {{1, -1}}, {{2, 3}}, {{4, 5}}, {{6, 7}}, {{8, 9}}, {{10, 11}},
}};

std::array<double, 11> defaultLower(bool right)
{
  if (right) {
    return {-1.585, 0.0, 0.0, -1.24, -1.17, -1.24, -1.17, -1.24, -1.17, -1.24, -1.17};
  }
  return {-0.785, -0.29, -0.44, -1.24, -1.57, -1.24, -1.57, -1.24, -1.57, -1.24, -1.57};
}

std::array<double, 11> defaultUpper(bool right)
{
  if (right) {
    return {0.0, 0.29, 0.44, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  }
  return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
}

}  // namespace

class HandNode : public rclcpp::Node
{
public:
  HandNode()
  : Node("qrby_hand")
  {
    baudrate_ = declare_parameter<int>("baudrate", 115200);
    const std::string side = declare_parameter<std::string>("side", "right");
    is_right_ = (side == "right");
    // The two CH340 adapters do not expose a stable serial number, so udev
    // binds them by USB path.  Device aliases follow the physical side.
    const std::string default_port = is_right_ ? "/dev/right_hand" : "/dev/left_hand";
    port_name_ = declare_parameter<std::string>("port", default_port);
    prefix_ = declare_parameter<std::string>("prefix", is_right_ ? "right_" : "left_");
    rate_hz_ = declare_parameter<double>("rate", 30.0);
    sensor_divisor_ = declare_parameter<double>("sensor_divisor", 3000.0);
    const bool connect_on_start = declare_parameter<bool>("connect_on_start", true);
    publish_urdf_joints_ = declare_parameter<bool>("publish_urdf_joints", true);
    read_angle_feedback_ = declare_parameter<bool>("read_angle_feedback", true);
    angle_query_timeout_ms_ = declare_parameter<int>("angle_query_timeout_ms", 30);

    for (int i = 0; i < kMotorCount; ++i) {
      motor_names_[static_cast<size_t>(i)] = prefix_ + kMotorSuffix[static_cast<size_t>(i)];
    }
    for (int i = 0; i < 11; ++i) {
      urdf_names_[static_cast<size_t>(i)] = prefix_ + "hand_joint" + std::to_string(i + 1);
    }
    urdf_lower_ = defaultLower(is_right_);
    urdf_upper_ = defaultUpper(is_right_);

    command_sub_ = create_subscription<qrby_hand::msg::HandCommand>(
      "~/command", rclcpp::QoS(1),
      std::bind(&HandNode::onCommand, this, std::placeholders::_1));
    joint_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "~/joint_cmd", rclcpp::QoS(1),
      std::bind(&HandNode::onJointCmd, this, std::placeholders::_1));

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 10);
    tactile_pub_ = create_publisher<qrby_hand::msg::Tactile>("~/tactile", 10);

    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/stop", std::bind(&HandNode::onStop, this, std::placeholders::_1, std::placeholders::_2));
    resume_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/resume",
      std::bind(&HandNode::onResume, this, std::placeholders::_1, std::placeholders::_2));
    force_param_srv_ = create_service<qrby_hand::srv::SetForceControl>(
      "~/set_force_control",
      std::bind(&HandNode::onSetForceControl, this, std::placeholders::_1, std::placeholders::_2));
    force_enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable_force_control",
      std::bind(&HandNode::onEnableForceControl, this, std::placeholders::_1, std::placeholders::_2));

    if (connect_on_start) {
      tryConnect();
    }

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&HandNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(), "QRBY hand  side=%s  port=%s  prefix=%s  angle_feedback=%s",
      side.c_str(), port_name_.c_str(), prefix_.c_str(), read_angle_feedback_ ? "true" : "false");
  }

  ~HandNode() override
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    serial_.close();
  }

private:
  bool connectLocked()
  {
    if (serial_.isOpen()) {
      return true;
    }
    if (!serial_.open(port_name_, baudrate_, false)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "open(%s) failed: %s", port_name_.c_str(),
        serial_.lastError().c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "connected %s @ %d", port_name_.c_str(), baudrate_);
    return true;
  }

  bool tryConnect()
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    return connectLocked();
  }

  bool writeFrame(const uint8_t * data, size_t n)
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (!connectLocked()) {
      return false;
    }
    const ssize_t written = serial_.writeBytes(data, n);
    return written == static_cast<ssize_t>(n);
  }

  void sendMove(
    uint8_t command, const std::array<uint8_t, kMotorCount> & enables,
    const std::array<uint8_t, kMotorCount> & angles)
  {
    const auto frame = makeMoveFrame(command, enables, angles);
    if (!writeFrame(frame.data(), frame.size())) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "write move frame failed");
      return;
    }
    if (command == kCmdMove) {
      last_angles_ = angles;
    }
  }

  void onCommand(const qrby_hand::msg::HandCommand::SharedPtr msg)
  {
    std::array<uint8_t, kMotorCount> enables{};
    std::array<uint8_t, kMotorCount> angles{};
    enables.fill(1);
    for (int i = 0; i < kMotorCount; ++i) {
      angles[static_cast<size_t>(i)] =
        clampAngle(static_cast<int>(std::lround(msg->angles[static_cast<size_t>(i)])));
    }
    sendMove(kCmdMove, enables, angles);
  }

  void onJointCmd(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::array<uint8_t, kMotorCount> enables{};
    std::array<uint8_t, kMotorCount> angles = last_angles_;
    enables.fill(1);
    bool any = false;

    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      const std::string & name = msg->name[i];
      const double pos = msg->position[i];
      for (int m = 0; m < kMotorCount; ++m) {
        if (name == motor_names_[static_cast<size_t>(m)]) {
          angles[static_cast<size_t>(m)] =
            clampAngle(static_cast<int>(std::lround(pos * kRadToDeg)));
          any = true;
        }
      }
      for (int j = 0; j < 11; ++j) {
        if (name != urdf_names_[static_cast<size_t>(j)]) {
          continue;
        }
        const int motor = urdfIndexToMotor(j + 1);
        if (motor < 0) {
          continue;
        }
        const double lo = urdf_lower_[static_cast<size_t>(j)];
        const double hi = urdf_upper_[static_cast<size_t>(j)];
        const double span = hi - lo;
        double nrm = 0.0;
        if (std::abs(span) > 1e-9) {
          nrm = (pos - hi) / (lo - hi);
        }
        nrm = std::clamp(nrm, 0.0, 1.0);
        angles[static_cast<size_t>(motor)] = clampAngle(static_cast<int>(std::lround(nrm * 90.0)));
        any = true;
      }
    }

    if (!any && msg->position.size() == static_cast<size_t>(kMotorCount) && msg->name.empty()) {
      for (int m = 0; m < kMotorCount; ++m) {
        angles[static_cast<size_t>(m)] =
          clampAngle(static_cast<int>(std::lround(msg->position[static_cast<size_t>(m)] * kRadToDeg)));
      }
      any = true;
    }
    if (any) {
      sendMove(kCmdMove, enables, angles);
    }
  }

  static int urdfIndexToMotor(int joint_number)
  {
    for (int m = 0; m < kMotorCount; ++m) {
      if (kMotorToUrdf[static_cast<size_t>(m)][0] == joint_number) {
        return m;
      }
    }
    return -1;
  }

  void onStop(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    std::array<uint8_t, kMotorCount> enables{};
    std::array<uint8_t, kMotorCount> angles{};
    enables.fill(1);
    sendMove(kCmdStop, enables, angles);
    response->success = true;
    response->message = "e-stop sent";
  }

  void onResume(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    std::array<uint8_t, kMotorCount> enables{};
    std::array<uint8_t, kMotorCount> angles{};
    enables.fill(1);
    sendMove(kCmdResume, enables, angles);
    response->success = true;
    response->message = "e-stop resume sent";
  }

  void onSetForceControl(
    const qrby_hand::srv::SetForceControl::Request::SharedPtr request,
    qrby_hand::srv::SetForceControl::Response::SharedPtr response)
  {
    std::array<uint8_t, kMotorCount> enable{};
    std::array<uint8_t, kMotorCount> speed{};
    std::array<uint8_t, kMotorCount> start{};
    std::array<uint8_t, kMotorCount> maxa{};
    std::array<uint16_t, kMotorCount> thr{};
    enable.fill(1);
    speed.fill(100);
    start.fill(0);
    maxa.fill(90);
    thr.fill(10);
    auto fill_u8 = [](const std::vector<uint8_t> & src, std::array<uint8_t, kMotorCount> & dst) {
      if (src.empty()) {
        return true;
      }
      if (src.size() != static_cast<size_t>(kMotorCount)) {
        return false;
      }
      std::copy(src.begin(), src.end(), dst.begin());
      return true;
    };
    auto fill_u16 = [](const std::vector<uint16_t> & src, std::array<uint16_t, kMotorCount> & dst) {
      if (src.empty()) {
        return true;
      }
      if (src.size() != static_cast<size_t>(kMotorCount)) {
        return false;
      }
      std::copy(src.begin(), src.end(), dst.begin());
      return true;
    };
    if (!fill_u8(request->enable, enable) || !fill_u8(request->speed, speed) ||
      !fill_u8(request->start_angle, start) || !fill_u8(request->max_angle, maxa) ||
      !fill_u16(request->threshold, thr))
    {
      response->success = false;
      response->message = "force-control arrays must be empty or length 6";
      return;
    }
    const auto frame = makeForceParamFrame(enable, speed, start, maxa, thr);
    response->success = writeFrame(frame.data(), frame.size());
    response->message = response->success ? "force-control parameters sent" : "serial write failed";
  }

  void onEnableForceControl(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response)
  {
    const auto frame = makeShortFrame(kCmdForceRun, request->data ? 0x01 : 0x00);
    response->success = writeFrame(frame.data(), frame.size());
    response->message = response->success ? (request->data ? "force control started" : "force control stopped")
                                          : "serial write failed";
  }

  void onTimer()
  {
    if (!serial_.isOpen() && !tryConnect()) {
      return;
    }
    if (read_angle_feedback_) {
      pollAngleFeedback();
    }
    pollTactile();
    publishJointStates();
  }

  void pollAngleFeedback()
  {
    const auto cmd = makeAngleQueryFrame();
    std::array<uint8_t, 12> buf{};
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      if (!serial_.isOpen()) {
        return;
      }
      serial_.flushInput();
      if (serial_.writeBytes(cmd.data(), cmd.size()) != static_cast<ssize_t>(cmd.size())) {
        return;
      }
      const ssize_t n = serial_.readExact(
        buf.data(), buf.size(), std::max(1, angle_query_timeout_ms_));
      if (n != static_cast<ssize_t>(buf.size())) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "angle feedback query timed out (received %zd/%zu bytes)", n, buf.size());
        return;
      }
    }

    std::array<uint8_t, kMotorCount> measured{};
    if (!parseAngleReply(buf.data(), buf.size(), measured)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "invalid angle feedback reply from hand");
      return;
    }
    last_angles_ = measured;
    RCLCPP_INFO_ONCE(
      get_logger(), "angle feedback active; measured motor angles are used for joint_states");
  }

  void pollTactile()
  {
    const auto cmd = makeTactilePollFrame();
    std::array<uint8_t, kTactileFrameSize> buf{};
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      if (!serial_.isOpen()) {
        return;
      }
      serial_.flushInput();
      if (serial_.writeBytes(cmd.data(), cmd.size()) != static_cast<ssize_t>(cmd.size())) {
        return;
      }
      const ssize_t n = serial_.readExact(buf.data(), buf.size(), 80);
      if (n != kTactileFrameSize) {
        return;
      }
    }
    std::array<uint16_t, kTactileRawCount> raw{};
    std::array<double, kFingerCount> sums{};
    if (!parseTactileFrame(buf.data(), buf.size(), raw, sums, sensor_divisor_)) {
      return;
    }
    qrby_hand::msg::Tactile msg;
    msg.header.stamp = now();
    msg.header.frame_id = prefix_ + "hand_base";
    std::copy(sums.begin(), sums.end(), msg.finger_sum.begin());
    std::copy(raw.begin(), raw.end(), msg.raw.begin());
    // Tactile.angles follows the latest measured motor feedback. If feedback
    // is disabled or unavailable, last_angles_ remains the last known
    // command/state so the snapshot stays self-contained.
    for (int i = 0; i < kMotorCount; ++i) {
      msg.angles[static_cast<size_t>(i)] = static_cast<double>(last_angles_[static_cast<size_t>(i)]);
    }
    tactile_pub_->publish(msg);
  }

  void publishJointStates()
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    if (publish_urdf_joints_) {
      js.name.assign(urdf_names_.begin(), urdf_names_.end());
      js.position.resize(11);
      for (int m = 0; m < kMotorCount; ++m) {
        const double nrm = static_cast<double>(last_angles_[static_cast<size_t>(m)]) / 90.0;
        for (int k = 0; k < 2; ++k) {
          const int jn = kMotorToUrdf[static_cast<size_t>(m)][static_cast<size_t>(k)];
          if (jn < 1) {
            continue;
          }
          const int j = jn - 1;
          const double lo = urdf_lower_[static_cast<size_t>(j)];
          const double hi = urdf_upper_[static_cast<size_t>(j)];
          js.position[static_cast<size_t>(j)] = hi + (lo - hi) * nrm;
        }
      }
    } else {
      js.name.assign(motor_names_.begin(), motor_names_.end());
      js.position.resize(kMotorCount);
      for (int m = 0; m < kMotorCount; ++m) {
        js.position[static_cast<size_t>(m)] =
          static_cast<double>(last_angles_[static_cast<size_t>(m)]) * kDegToRad;
      }
    }
    // The hand protocol currently has no measured velocity feedback.  Still
    // publish an explicit zero array with the same length as position so the
    // JointState message is structurally complete and downstream collectors
    // do not have to interpret an empty velocity field.
    js.velocity.assign(js.position.size(), 0.0);
    joint_pub_->publish(js);
  }

  std::string port_name_;
  int baudrate_{115200};
  bool is_right_{false};
  std::string prefix_;
  double rate_hz_{20.0};
  double sensor_divisor_{3000.0};
  bool publish_urdf_joints_{true};
  bool read_angle_feedback_{true};
  int angle_query_timeout_ms_{30};

  std::array<std::string, kMotorCount> motor_names_{};
  std::array<std::string, 11> urdf_names_{};
  std::array<double, 11> urdf_lower_{};
  std::array<double, 11> urdf_upper_{};
  std::array<uint8_t, kMotorCount> last_angles_{};

  SerialPort serial_;
  std::mutex serial_mutex_;

  rclcpp::Subscription<qrby_hand::msg::HandCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<qrby_hand::msg::Tactile>::SharedPtr tactile_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Service<qrby_hand::srv::SetForceControl>::SharedPtr force_param_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr force_enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace qrby_hand

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<qrby_hand::HandNode>());
  rclcpp::shutdown();
  return 0;
}
