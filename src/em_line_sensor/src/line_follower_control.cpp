#include "em_line_sensor/line_follower_control.hpp"

namespace em_line_sensor
{

LineFollowerCommand compute_line_follower_command(
  bool detected,
  int error,
  bool sensor_fresh,
  const LineFollowerConfig & config,
  LineFollowerState * state)
{
  if (!sensor_fresh) {
    if (state != nullptr) {
      state->has_previous_error = false;
      state->previous_error = 0;
    }
    return {};
  }

  if (!detected) {
    if (state != nullptr) {
      state->has_previous_error = false;
      state->previous_error = 0;
    }

    if (!config.search_when_lost) {
      return {};
    }

    LineFollowerCommand command;
    command.angular_z = -std::abs(config.lost_search_angular_z);
    return command;
  }

  const int full_scale = std::max(1, config.error_full_scale);
  const double normalized_error =
    std::min(1.0, std::abs(static_cast<double>(error)) / static_cast<double>(full_scale));
  const double min_scale = std::max(0.0, std::min(1.0, config.min_speed_scale));
  const double speed_scale = 1.0 - ((1.0 - min_scale) * normalized_error);

  double derivative = 0.0;
  if (state != nullptr && state->has_previous_error) {
    derivative = static_cast<double>(error - state->previous_error);
  }

  double angular_z = -(config.kp * static_cast<double>(error) + config.kd * derivative);
  const double max_angular = std::abs(config.max_angular_z);
  angular_z = std::max(-max_angular, std::min(max_angular, angular_z));

  if (state != nullptr) {
    state->has_previous_error = true;
    state->previous_error = error;
  }

  LineFollowerCommand command;
  command.linear_x = std::max(0.0, config.base_speed) * speed_scale;
  command.angular_z = angular_z;
  return command;
}

}  // namespace em_line_sensor
