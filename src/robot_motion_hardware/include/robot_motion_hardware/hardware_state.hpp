#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_motion_hardware
{
struct JointState
{
  double position{};
  double velocity{};
  double effort{};  // Measured or simulated joint effort.

  bool valid() const noexcept
  {
    return std::isfinite(position) && std::isfinite(velocity) && std::isfinite(effort);
  }
};

// One complete feedback sample in HardwareInfo::joints order.
struct HardwareState
{
  HardwareState() = default;
  explicit HardwareState(std::size_t joint_count) : joints(joint_count)
  {
  }

  std::uint64_t sequence{};
  std::chrono::steady_clock::time_point stamp{};  // Host time of sampling or reception.
  std::vector<JointState> joints;
};
}  // namespace robot_motion_hardware
