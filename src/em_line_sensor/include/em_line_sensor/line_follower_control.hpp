#ifndef EM_LINE_SENSOR__LINE_FOLLOWER_CONTROL_HPP_
#define EM_LINE_SENSOR__LINE_FOLLOWER_CONTROL_HPP_

#include <algorithm>
#include <cmath>

namespace em_line_sensor
{

struct LineFollowerConfig
{
  double base_speed = 0.06;
  double min_speed_scale = 0.45;
  double kp = 0.008;
  double kd = 0.0;
  double max_angular_z = 0.5;
  int error_full_scale = 100;
  bool search_when_lost = false;
  double lost_search_angular_z = 0.25;
};

struct LineFollowerState
{
  bool has_previous_error = false;
  int previous_error = 0;
};

struct LineFollowerCommand
{
  double linear_x = 0.0;
  double angular_z = 0.0;
};

LineFollowerCommand compute_line_follower_command(
  bool detected,
  int error,
  bool sensor_fresh,
  const LineFollowerConfig & config,
  LineFollowerState * state);

}  // namespace em_line_sensor

#endif  // EM_LINE_SENSOR__LINE_FOLLOWER_CONTROL_HPP_
