#pragma once

#include <robot_motion_hardware/joint_command.hpp>

#include <optional>

namespace robot_motion_hardware
{
enum class HardwareMode
{
  kPassive,
  kHold,
  kControl
};

// One instance per actuated joint, owned by the driver's simulation or bus thread.
class JointHold
{
public:
  HardwareMode mode() const noexcept { return mode_; }
  double position() const noexcept { return position_; }

  void deactivate() noexcept
  {
    mode_ = HardwareMode::kPassive;
    impedance_ = false;
  }

  void activate(double measured_position) noexcept
  {
    position_ = measured_position;
    mode_ = HardwareMode::kHold;
    impedance_ = false;
  }

  // A null command means the driver has no fresh frame. Capture only on entry so that
  // subsequent feedback cannot drag the reference along with a drifting joint.
  void update(double measured_position, const JointCommand* command) noexcept
  {
    if(mode_ == HardwareMode::kPassive)
    {
      return;
    }
    if(command)
    {
      const bool impedance = command->kp > 0.0 || command->kd > 0.0;
      if(impedance || command->effort != 0.0)
      {
        mode_ = HardwareMode::kControl;
        impedance_ = impedance;
        return;
      }
      if(!impedance_)
      {
        return;  // An explicit zero in a live torque stream is still a torque command.
      }
    }
    if(mode_ == HardwareMode::kControl)
    {
      activate(measured_position);
    }
  }

  // For drivers with a motor-side position loop. Gains must be calibrated per joint.
  std::optional<JointCommand> hold_command(double kp, double kd) const noexcept
  {
    const JointCommand command{ position_, 0.0, 0.0, kp, kd };
    if(mode_ != HardwareMode::kHold || kp <= 0.0 || !command.valid())
    {
      return std::nullopt;
    }
    return command;
  }

private:
  HardwareMode mode_{ HardwareMode::kPassive };
  double position_{};
  bool impedance_{};
};
}  // namespace robot_motion_hardware
