#include "sri_ftsensor/m4313_parser.hpp"
#include "sri_ftsensor/serial_port.hpp"

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace sri_ftsensor
{

class FtNode : public rclcpp::Node
{
public:
  FtNode()
  : Node("sri_ftsensor")
  {
    port_name_ = declare_parameter<std::string>("port", "/dev/left_sri");
    baudrate_ = declare_parameter<int>("baudrate", 230400);
    frame_id_ = declare_parameter<std::string>("frame_id", "left_sensor_link");
    const bool connect_on_start = declare_parameter<bool>("connect_on_start", true);

    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("~/wrench", rclcpp::SensorDataQoS());
    tare_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/tare", std::bind(&FtNode::onTare, this, std::placeholders::_1, std::placeholders::_2));
    clear_tare_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_tare",
      std::bind(&FtNode::onClearTare, this, std::placeholders::_1, std::placeholders::_2));

    if (connect_on_start) {
      tryConnect();
    }

    // 250 Hz stream; poll a bit faster than one frame so the buffer does not grow.
    timer_ = create_wall_timer(
      std::chrono::milliseconds(2), std::bind(&FtNode::onTimer, this));

    stats_timer_ = create_wall_timer(
      std::chrono::seconds(2), std::bind(&FtNode::onStats, this));

    RCLCPP_INFO(
      get_logger(), "SRI M4313M1A  port=%s  baud=%d  frame_id=%s", port_name_.c_str(), baudrate_,
      frame_id_.c_str());
  }

  ~FtNode() override { serial_.close(); }

private:
  bool tryConnect()
  {
    if (serial_.isOpen()) {
      return true;
    }
    if (!serial_.open(port_name_, baudrate_, true)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "open(%s) failed: %s", port_name_.c_str(),
        serial_.lastError().c_str());
      return false;
    }
    buffer_.clear();
    RCLCPP_INFO(get_logger(), "connected %s @ %d 8E1", port_name_.c_str(), baudrate_);
    return true;
  }

  void onTare(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (!have_sample_) {
      response->success = false;
      response->message = "no wrench sample yet";
      return;
    }
    offset_ = last_;
    tare_enabled_ = true;
    response->success = true;
    response->message = "tare captured from current wrench";
  }

  void onClearTare(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    tare_enabled_ = false;
    offset_ = Wrench{};
    response->success = true;
    response->message = "tare cleared";
  }

  void onTimer()
  {
    if (!serial_.isOpen() && !tryConnect()) {
      return;
    }
    uint8_t chunk[128];
    const ssize_t n = serial_.readBytes(chunk, sizeof(chunk), 2);
    if (n < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "serial read failed: %s", serial_.lastError().c_str());
      serial_.close();
      return;
    }
    if (n > 0) {
      bytes_in_ += static_cast<size_t>(n);
      buffer_.insert(buffer_.end(), chunk, chunk + n);
      if (buffer_.size() > 4096) {
        buffer_.erase(buffer_.begin(), buffer_.end() - 1024);
      }
    }
    drainBuffer();
  }

  void onStats()
  {
    // RCLCPP_INFO(
    //   get_logger(), "rx=%zu B  ok=%zu  crc_fail=%zu  no_header=%zu", bytes_in_, frames_ok_,
    //   frames_crc_fail_, no_header_);
    bytes_in_ = 0;
    frames_ok_ = 0;
    frames_crc_fail_ = 0;
    no_header_ = 0;
  }

  void drainBuffer()
  {
    while (buffer_.size() >= static_cast<size_t>(kFrameSize)) {
      size_t start = buffer_.size();
      for (size_t i = 0; i + 1 < buffer_.size(); ++i) {
        if (buffer_[i] == kHeader0 && buffer_[i + 1] == kHeader1) {
          start = i;
          break;
        }
      }
      if (start >= buffer_.size()) {
        ++no_header_;
        if (!buffer_.empty() && buffer_.back() == kHeader0) {
          buffer_.erase(buffer_.begin(), buffer_.end() - 1);
        } else {
          buffer_.clear();
        }
        return;
      }
      if (start > 0) {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(start));
      }
      if (buffer_.size() < static_cast<size_t>(kFrameSize)) {
        return;
      }
      uint8_t frame[kFrameSize];
      std::copy(buffer_.begin(), buffer_.begin() + kFrameSize, frame);
      Wrench wrench;
      if (parseFrame(frame, wrench)) {
        ++frames_ok_;
        publish(wrench);
        buffer_.erase(buffer_.begin(), buffer_.begin() + kFrameSize);
      } else {
        ++frames_crc_fail_;
        if (frames_crc_fail_ == 1) {
          RCLCPP_WARN(
            get_logger(),
            "first CRC miss: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
            frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[7],
            frame[8], frame[9], frame[10], frame[11]);
        }
        buffer_.erase(buffer_.begin());
      }
    }
  }

  void publish(const Wrench & wrench)
  {
    last_ = wrench;
    have_sample_ = true;
    geometry_msgs::msg::WrenchStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.wrench.force.x = wrench.fx - (tare_enabled_ ? offset_.fx : 0.0);
    msg.wrench.force.y = wrench.fy - (tare_enabled_ ? offset_.fy : 0.0);
    msg.wrench.force.z = wrench.fz - (tare_enabled_ ? offset_.fz : 0.0);
    msg.wrench.torque.x = wrench.mx - (tare_enabled_ ? offset_.mx : 0.0);
    msg.wrench.torque.y = wrench.my - (tare_enabled_ ? offset_.my : 0.0);
    msg.wrench.torque.z = wrench.mz - (tare_enabled_ ? offset_.mz : 0.0);
    wrench_pub_->publish(msg);
  }

  std::string port_name_;
  int baudrate_{230400};
  std::string frame_id_;
  SerialPort serial_;
  std::vector<uint8_t> buffer_;
  Wrench last_{};
  Wrench offset_{};
  bool have_sample_{false};
  bool tare_enabled_{false};
  size_t bytes_in_{0};
  size_t frames_ok_{0};
  size_t frames_crc_fail_{0};
  size_t no_header_{0};

  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_tare_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace sri_ftsensor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sri_ftsensor::FtNode>());
  rclcpp::shutdown();
  return 0;
}
