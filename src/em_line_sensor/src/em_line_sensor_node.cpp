#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "serial/serial.h"
#include "em_line_sensor/msg/em_line_pair.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/multi_array_dimension.hpp"

#include "em_line_sensor/eml_protocol.hpp"

using namespace std::chrono_literals;

namespace em_line_sensor
{

class EmLineSensorNode : public rclcpp::Node
{
public:
  EmLineSensorNode()
  : Node("em_line_sensor_node")
  {
    port_name_ = this->declare_parameter<std::string>("port_name", "/dev/em_line_sensor");
    baud_rate_ = this->declare_parameter<int>("baud_rate", 115200);
    topic_name_ = this->declare_parameter<std::string>("topic_name", "/em_line");
    pair_topic_name_ = this->declare_parameter<std::string>("pair_topic_name", "/em_line_pair");
    poll_ms_ = this->declare_parameter<int>("poll_ms", 10);
    data_timeout_sec_ = this->declare_parameter<double>("data_timeout_sec", 3.0);
    require_pair_ = this->declare_parameter<bool>("require_pair", false);
    if (poll_ms_ <= 0 || !std::isfinite(data_timeout_sec_) || data_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("poll_ms and data_timeout_sec must be positive and finite");
    }

    publisher_ = this->create_publisher<std_msgs::msg::Int16MultiArray>(topic_name_, 20);
    pair_publisher_ = this->create_publisher<msg::EmLinePair>(pair_topic_name_, 20);
    open_serial();

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(poll_ms_),
      std::bind(&EmLineSensorNode::poll_serial, this));
  }

  bool restart_requested() const {return restart_requested_;}

private:
  using SteadyClock = std::chrono::steady_clock;

  void request_restart(const std::string & reason)
  {
    if (restart_requested_) {
      return;
    }
    restart_requested_ = true;
    RCLCPP_ERROR(get_logger(), "EM watchdog: %s; exiting for launch respawn", reason.c_str());
    rclcpp::shutdown();
  }

  void open_serial()
  {
    try {
      serial_port_.setPort(port_name_);
      serial_port_.setBaudrate(static_cast<uint32_t>(baud_rate_));
      serial::Timeout timeout = serial::Timeout::simpleTimeout(20);
      serial_port_.setTimeout(timeout);
      serial_port_.open();
      serial_port_.flushInput();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(
        this->get_logger(),
        "can not open em line serial port %s: %s; watchdog will request restart",
        port_name_.c_str(), error.what());
      return;
    }

    if (serial_port_.isOpen()) {
      RCLCPP_INFO(
        this->get_logger(),
        "em line serial port opened: %s at %d baud, publishing %s",
        port_name_.c_str(),
        baud_rate_,
        topic_name_.c_str());
    }
  }

  void poll_serial()
  {
    if (restart_requested_) {
      return;
    }
    const double age = std::chrono::duration<double>(
      SteadyClock::now() - last_valid_frame_).count();
    if (age >= data_timeout_sec_) {
      request_restart("no valid " + std::string(require_pair_ ? "EML2" : "EML/EML2") +
        " frame for " + std::to_string(age) + " seconds on " + port_name_);
      return;
    }
    if (!serial_port_.isOpen()) {
      return;
    }

    std::string line;
    try {
      line = serial_port_.readline(128, "\n");
    } catch (const std::exception & error) {
      request_restart("serial read failed: " + std::string(error.what()));
      return;
    }

    if (line.empty()) {
      return;
    }

    const auto frame = parse_eml_line(line);
    if (!frame) {
      bad_frame_count_++;
      if (bad_frame_count_ % 50 == 0) {
        RCLCPP_WARN(
          this->get_logger(),
          "ignored %u invalid EML serial lines, last='%s'",
          bad_frame_count_,
          line.c_str());
      }
      return;
    }

    publish_frame(*frame);
    // Absence of the wire (det=0) is valid data. In dual-module mode,
    // legacy front-only frames must not hide loss of /em_line_pair.
    if (!require_pair_ || frame->has_rear) {
      last_valid_frame_ = SteadyClock::now();
    }
  }

  void publish_frame(const EmlFrame & frame)
  {
    std_msgs::msg::Int16MultiArray legacy_msg;
    std_msgs::msg::MultiArrayDimension dim;
    dim.label = "det,err,pos,sum,l,m,r";
    dim.size = 7;
    dim.stride = 7;
    legacy_msg.layout.dim.push_back(dim);

    legacy_msg.data.push_back(frame.detected ? 1 : 0);
    legacy_msg.data.push_back(frame.error);
    legacy_msg.data.push_back(frame.position);
    legacy_msg.data.push_back(static_cast<int16_t>(frame.sum));
    legacy_msg.data.push_back(static_cast<int16_t>(frame.left));
    legacy_msg.data.push_back(static_cast<int16_t>(frame.middle));
    legacy_msg.data.push_back(static_cast<int16_t>(frame.right));

    publisher_->publish(legacy_msg);

    if (frame.has_rear) {
      em_line_sensor::msg::EmLinePair pair;
      pair.header.stamp = this->now();
      pair.header.frame_id = "em_line_sensor";
      pair.sequence = frame.seq;
      pair.front_detected = frame.detected;
      pair.front_error = frame.error;
      pair.front_position = frame.position;
      pair.front_sum = frame.sum;
      pair.front_left = frame.left;
      pair.front_middle = frame.middle;
      pair.front_right = frame.right;
      pair.rear_detected = frame.rear_detected;
      pair.rear_error = frame.rear_error;
      pair.rear_position = frame.rear_position;
      pair.rear_sum = frame.rear_sum;
      pair.rear_left = frame.rear_left;
      pair.rear_middle = frame.rear_middle;
      pair.rear_right = frame.rear_right;
      pair_publisher_->publish(pair);
    }
  }

  std::string port_name_;
  std::string topic_name_;
  std::string pair_topic_name_;
  int baud_rate_;
  int poll_ms_;
  double data_timeout_sec_;
  bool require_pair_;
  bool restart_requested_ = false;
  SteadyClock::time_point last_valid_frame_ = SteadyClock::now();
  uint32_t bad_frame_count_ = 0;
  serial::Serial serial_port_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr publisher_;
  rclcpp::Publisher<msg::EmLinePair>::SharedPtr pair_publisher_;
};

}  // namespace em_line_sensor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<em_line_sensor::EmLineSensorNode>();
    rclcpp::spin(node);
    result = node->restart_requested() ? 1 : 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("em_line_sensor_node"), "node failed: %s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
