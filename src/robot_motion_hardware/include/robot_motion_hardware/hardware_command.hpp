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

  bool fresh(std::chrono::steady_clock::time_point now, std::chrono::duration<double> timeout) const noexcept
  {
    return sequence != 0 && now >= stamp && now - stamp < timeout;
  }
};
}  // namespace robot_motion_hardware
