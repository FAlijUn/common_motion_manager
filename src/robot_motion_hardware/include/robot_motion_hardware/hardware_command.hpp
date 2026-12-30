#pragma once

#include <robot_motion_hardware/joint_command.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_motion_hardware
{
// One complete command batch in HardwareInfo::joints order.
struct HardwareCommand
{
  HardwareCommand() = default;
  explicit HardwareCommand(std::size_t joint_count) : joints(joint_count)
  {
  }

  std::uint64_t sequence{};
  std::chrono::steady_clock::time_point stamp{};  // Host time of command generation.
  std::vector<JointCommand> joints;
};
}  // namespace robot_motion_hardware
