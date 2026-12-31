#pragma once

#include <robot_common/state_frame.hpp>

namespace robot_motion_hardware
{
// Feedback in HardwareInfo::joints order, stamped at sampling or reception.
struct HardwareState : robot_common::StateFrame
{
  explicit HardwareState(std::size_t joint_count = 0) : StateFrame(joint_count)
  {
  }

  explicit HardwareState(const std::vector<std::string>& names, const std::vector<std::string>& imu_frames = {})
    : StateFrame(names, imu_frames)
  {
  }
};
}  // namespace robot_motion_hardware
