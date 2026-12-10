#include <gtest/gtest.h>

#include "em_line_sensor/line_follower_control.hpp"

TEST(LineFollowerControl, StopsWhenLineIsNotDetected)
{
  em_line_sensor::LineFollowerConfig config;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(false, 0, true, config, &state);

  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
  EXPECT_FALSE(state.has_previous_error);
}

TEST(LineFollowerControl, TurnsRightToSearchWhenLineIsNotDetected)
{
  em_line_sensor::LineFollowerConfig config;
  config.search_when_lost = true;
  config.lost_search_angular_z = 0.30;
  em_line_sensor::LineFollowerState state;
  state.has_previous_error = true;
  state.previous_error = 20;

  const auto cmd = em_line_sensor::compute_line_follower_command(false, 0, true, config, &state);

  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_NEAR(cmd.angular_z, -0.30, 1e-9);
  EXPECT_FALSE(state.has_previous_error);
}

TEST(LineFollowerControl, StopsWhenSearchIsEnabledButSensorDataIsStale)
{
  em_line_sensor::LineFollowerConfig config;
  config.search_when_lost = true;
  config.lost_search_angular_z = 0.30;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(false, 0, false, config, &state);

  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
}

TEST(LineFollowerControl, StopsWhenSensorDataIsStale)
{
  em_line_sensor::LineFollowerConfig config;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(true, 20, false, config, &state);

  EXPECT_DOUBLE_EQ(cmd.linear_x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular_z, 0.0);
  EXPECT_FALSE(state.has_previous_error);
}

TEST(LineFollowerControl, TurnsLeftWhenLineErrorIsNegative)
{
  em_line_sensor::LineFollowerConfig config;
  config.base_speed = 0.10;
  // Half-scale error interpolates between 0.10 and 0.05 m/s.
  config.min_speed_scale = 0.50;
  config.kp = 0.01;
  config.max_angular_z = 1.0;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(true, -50, true, config, &state);

  EXPECT_NEAR(cmd.linear_x, 0.075, 1e-9);
  EXPECT_NEAR(cmd.angular_z, 0.5, 1e-9);
  EXPECT_TRUE(state.has_previous_error);
  EXPECT_EQ(state.previous_error, -50);
}

TEST(LineFollowerControl, TurnsRightWhenLineErrorIsPositive)
{
  em_line_sensor::LineFollowerConfig config;
  config.base_speed = 0.10;
  // Set the speed fixture explicitly instead of relying on tuned defaults.
  config.min_speed_scale = 0.50;
  config.kp = 0.01;
  config.max_angular_z = 1.0;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(true, 50, true, config, &state);

  EXPECT_NEAR(cmd.linear_x, 0.075, 1e-9);
  EXPECT_NEAR(cmd.angular_z, -0.5, 1e-9);
  EXPECT_TRUE(state.has_previous_error);
  EXPECT_EQ(state.previous_error, 50);
}

TEST(LineFollowerControl, ClampsAngularVelocity)
{
  em_line_sensor::LineFollowerConfig config;
  config.kp = 0.02;
  config.max_angular_z = 0.35;
  em_line_sensor::LineFollowerState state;

  const auto cmd = em_line_sensor::compute_line_follower_command(true, 100, true, config, &state);

  EXPECT_NEAR(cmd.angular_z, -0.35, 1e-9);
}

TEST(LineFollowerControl, UsesDerivativeTermAfterFirstSample)
{
  em_line_sensor::LineFollowerConfig config;
  config.kp = 0.0;
  config.kd = 0.01;
  config.max_angular_z = 1.0;
  em_line_sensor::LineFollowerState state;

  const auto first = em_line_sensor::compute_line_follower_command(true, 10, true, config, &state);
  const auto second = em_line_sensor::compute_line_follower_command(true, 30, true, config, &state);

  EXPECT_NEAR(first.angular_z, 0.0, 1e-9);
  EXPECT_NEAR(second.angular_z, -0.2, 1e-9);
}
