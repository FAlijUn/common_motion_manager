#pragma once

#include <robot_common/control_mode.hpp>

#include <limits>
#include <string>
#include <vector>

namespace robot_config
{
struct TrajectoryConfig
{
  std::vector<double> max_velocity;
  std::vector<double> max_acceleration;
  std::vector<double> max_jerk;
  double duration{};  // Default JTC segment duration in seconds.

  bool has_ruckig_limits() const noexcept
  {
    return !max_velocity.empty() || !max_acceleration.empty() || !max_jerk.empty();
  }
};

struct ControllerConfig
{
  std::vector<std::string> joints;
  robot_common::ControlMode control_mode{robot_common::ControlMode::kDirect};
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
