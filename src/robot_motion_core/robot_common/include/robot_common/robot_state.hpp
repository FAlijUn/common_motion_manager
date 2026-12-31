#pragma once

#include <robot_common/state_frame.hpp>

namespace robot_common
{
// One whole-robot snapshot in RobotStateReader::joint_names() order.
struct RobotState : StateFrame
{
  explicit RobotState(std::size_t joint_count = 0) : StateFrame(joint_count)
  {
  }

  explicit RobotState(const std::vector<std::string>& names, const std::vector<std::string>& imu_frames = {})
    : StateFrame(names, imu_frames)
  {
  }

  bool is_stale(std::chrono::steady_clock::duration timeout) const noexcept
  {
    return std::chrono::steady_clock::now() - stamp >= timeout;
  }
};
}  // namespace robot_common
