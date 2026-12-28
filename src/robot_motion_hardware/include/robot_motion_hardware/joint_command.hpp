#pragma once

#include <array>
#include <cmath>

namespace robot_motion_hardware
{
// The controller and hardware share the same five command fields.
struct JointCommand
{
  double position{};
  double velocity{};
  double effort{};  // Feedforward only.
  double kp{};
  double kd{};

  bool valid() const
  {
    return std::isfinite(position) && std::isfinite(velocity) && std::isfinite(effort) &&
           std::isfinite(kp) && std::isfinite(kd) && kp >= 0 && kd >= 0;
  }
};

struct CommandField
{
  const char* name;
  double JointCommand::*value;
};

inline constexpr std::array kCommandFields{
    CommandField{"position", &JointCommand::position}, CommandField{"velocity", &JointCommand::velocity},
    CommandField{"effort", &JointCommand::effort}, CommandField{"kp", &JointCommand::kp},
    CommandField{"kd", &JointCommand::kd}};
}  // namespace robot_motion_hardware
