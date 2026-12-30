#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_common
{
struct JointState
{
  double position{};
  double velocity{};
  double effort{};  // Feedback torque or force.

  bool valid() const noexcept
  {
    return std::isfinite(position) && std::isfinite(velocity) && std::isfinite(effort);
  }
};

// One whole-robot snapshot in RobotStateReader::joint_names() order.
struct RobotState
{
  RobotState() = default;
  explicit RobotState(std::size_t joint_count) : joints(joint_count)
  {
  }

  std::uint64_t sequence{};
  std::chrono::steady_clock::time_point stamp{};
  std::vector<JointState> joints;

  bool is_stale(std::chrono::steady_clock::duration timeout) const noexcept
  {
    return std::chrono::steady_clock::now() - stamp >= timeout;
  }
};
}  // namespace robot_common
