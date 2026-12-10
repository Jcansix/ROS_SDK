#include <chrono>
#include <algorithm>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"

#include "em_line_sensor/line_follower_control.hpp"
#include "em_line_sensor/msg/em_line_pair.hpp"

using namespace std::chrono_literals;

namespace em_line_sensor
{

class EmLineFollowerNode : public rclcpp::Node
{
public:
  EmLineFollowerNode()
  : Node("em_line_follower_node")
  {
    pair_topic_ = this->declare_parameter<std::string>("pair_topic", "/em_line_pair");
    legacy_line_topic_ = this->declare_parameter<std::string>("legacy_line_topic", "/em_line");
    sensor_side_ = this->declare_parameter<std::string>("sensor_side", "front");
    if (sensor_side_ != "front" && sensor_side_ != "rear") {
      throw std::invalid_argument("sensor_side must be front or rear");
    }
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    follow_enable_topic_ =
      this->declare_parameter<std::string>("follow_enable_topic", "/em_line_follow_enable");
    enabled_ = this->declare_parameter<bool>("follow_enabled", true);
    publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 30.0);
    lost_timeout_ms_ = this->declare_parameter<int>("lost_timeout_ms", 300);
    config_.base_speed = this->declare_parameter<double>("base_speed", 0.06);
    config_.min_speed_scale = this->declare_parameter<double>("min_speed_scale", 0.45);
    config_.kp = this->declare_parameter<double>("kp", 0.008);
    config_.kd = this->declare_parameter<double>("kd", 0.0);
    config_.max_angular_z = this->declare_parameter<double>("max_angular_z", 0.5);
    config_.error_full_scale = this->declare_parameter<int>("error_full_scale", 100);
    error_offset_ = this->declare_parameter<int>("error_offset", 0);
    if (error_offset_ < -32768 || error_offset_ > 32767) {
      throw std::invalid_argument("error_offset must fit signed 16-bit sensor error");
    }
    config_.search_when_lost = this->declare_parameter<bool>("search_when_lost", false);
    config_.lost_search_angular_z = this->declare_parameter<double>("lost_search_angular_z", 0.25);

    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    pair_sub_ = this->create_subscription<msg::EmLinePair>(
      pair_topic_,
      10,
      std::bind(&EmLineFollowerNode::pair_callback, this, std::placeholders::_1));
    if (sensor_side_ == "front" && !legacy_line_topic_.empty()) {
      legacy_line_sub_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
        legacy_line_topic_, 10,
        std::bind(&EmLineFollowerNode::legacy_line_callback, this, std::placeholders::_1));
    }

    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      follow_enable_topic_,
      10,
      std::bind(&EmLineFollowerNode::enable_callback, this, std::placeholders::_1));

    const auto timer_period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(timer_period),
      std::bind(&EmLineFollowerNode::publish_control, this));

    RCLCPP_INFO(
      this->get_logger(),
      "em line follower started: %s -> %s, speed %.3f, kp %.4f, max angular %.3f",
      pair_topic_.c_str(),
      cmd_vel_topic_.c_str(),
      config_.base_speed,
      config_.kp,
      config_.max_angular_z);
    RCLCPP_INFO(this->get_logger(), "using %s electromagnetic module", sensor_side_.c_str());
    RCLCPP_INFO(this->get_logger(), "sensor error zero offset: %d", error_offset_);
    RCLCPP_INFO(
      this->get_logger(),
      "line follower initial state: %s, enable topic: %s",
      enabled_ ? "enabled" : "disabled",
      follow_enable_topic_.c_str());
  }

private:
  void enable_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (enabled_ == msg->data) {
      return;
    }

    enabled_ = msg->data;
    control_state_ = LineFollowerState();
    if (!enabled_) {
      geometry_msgs::msg::Twist stop;
      cmd_vel_pub_->publish(stop);
    }
    RCLCPP_INFO(
      this->get_logger(),
      "line follower %s",
      enabled_ ? "enabled" : "disabled");
  }

  void update_line(bool detected, int error, int position, int sum)
  {
    detected_ = detected;
    raw_error_ = error;
    error_ = error - error_offset_;
    position_ = position;
    sum_ = sum;
    last_line_stamp_ = this->now();
    has_line_sample_ = true;
  }

  void pair_callback(const msg::EmLinePair::SharedPtr msg)
  {
    if (sensor_side_ == "front") {
      update_line(msg->front_detected, msg->front_error, msg->front_position, msg->front_sum);
    } else {
      update_line(msg->rear_detected, msg->rear_error, msg->rear_position, msg->rear_sum);
    }
  }

  void legacy_line_callback(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 7) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "ignored /em_line message with %zu values, expected at least 7",
        msg->data.size());
      return;
    }

    update_line(msg->data[0] != 0, msg->data[1], msg->data[2], msg->data[3]);
  }

  void publish_control()
  {
    if (!enabled_) {
      return;
    }

    const bool fresh = has_line_sample_ &&
      ((this->now() - last_line_stamp_).nanoseconds() <
      static_cast<int64_t>(lost_timeout_ms_) * 1000000LL);

    const auto follower_cmd =
      compute_line_follower_command(detected_, error_, fresh, config_, &control_state_);

    geometry_msgs::msg::Twist twist;
    twist.linear.x = follower_cmd.linear_x;
    twist.angular.z = follower_cmd.angular_z;
    cmd_vel_pub_->publish(twist);

    if (!fresh) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "no fresh /em_line data, publishing stop");
      return;
    }

    if (!detected_) {
      if (config_.search_when_lost) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "line not detected, turning right to search");
      } else {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          2000,
          "line not detected, publishing stop");
      }
      return;
    }

    RCLCPP_DEBUG(
      this->get_logger(),
      "det=%d raw_err=%d err=%d pos=%d sum=%d -> vx=%.3f wz=%.3f",
      detected_ ? 1 : 0,
      raw_error_,
      error_,
      position_,
      sum_,
      twist.linear.x,
      twist.angular.z);
  }

  std::string pair_topic_;
  std::string legacy_line_topic_;
  std::string sensor_side_;
  std::string cmd_vel_topic_;
  std::string follow_enable_topic_;
  double publish_rate_hz_;
  int lost_timeout_ms_;
  bool enabled_ = true;
  bool has_line_sample_ = false;
  bool detected_ = false;
  int error_ = 0;
  int raw_error_ = 0;
  int error_offset_ = 0;
  int position_ = 0;
  int sum_ = 0;
  rclcpp::Time last_line_stamp_;
  LineFollowerConfig config_;
  LineFollowerState control_state_;
  rclcpp::Subscription<msg::EmLinePair>::SharedPtr pair_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr legacy_line_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace em_line_sensor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<em_line_sensor::EmLineFollowerNode>());
  rclcpp::shutdown();
  return 0;
}
