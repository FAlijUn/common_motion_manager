#pragma once

#include <robot_common/control_mode.hpp>

#include <optional>
#include <string>
#include <vector>

namespace robot_common
{
// One publication can update several complete controller groups together.
struct MotionTarget
{
  struct Joint
  {
    std::string name;
    double position{};
    double velocity{};
    double effort{};
    double kp{};
    double kd{};
  };

  std::string controller;
  std::vector<Joint> joints;
  // Per-frame override. Omit to use the controller's configured default.
  std::optional<ControlMode> control_mode{};
  double minimum_duration{};  // Seconds: lower bound for Ruckig, segment duration for JTC.
};

// One task-side producer. A publisher belongs to one controller run only.
class MotionTargetPublisher
{
public:
  virtual ~MotionTargetPublisher() = default;
  virtual const std::vector<MotionTarget>& layout() const noexcept = 0;
  virtual bool publish(const std::vector<MotionTarget>& targets) = 0;
};
}  // namespace robot_common
