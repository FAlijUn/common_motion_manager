#pragma once

#include <limits>
#include <string>
#include <vector>

namespace robot_config
{
enum class ControlMode
{
  kDirect,
  kRuckig,
  kJtc
};

struct TrajectoryConfig
{
  double duration{};  // JTC segment duration in seconds.
  std::vector<double> max_velocity;
  std::vector<double> max_acceleration;
  std::vector<double> max_jerk;
};

struct ControllerConfig
{
  std::vector<std::string> joints;
  ControlMode control_mode{ControlMode::kDirect};
  TrajectoryConfig trajectory;
  double command_timeout{0.1};
  double ramp_duration{0.1};
  double max_position{std::numeric_limits<double>::max()};
  double max_velocity{std::numeric_limits<double>::max()};
  double max_effort{std::numeric_limits<double>::max()};
  double max_kp{std::numeric_limits<double>::max()};
  double max_kd{std::numeric_limits<double>::max()};
};
}  // namespace robot_config
