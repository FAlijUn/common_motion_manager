#pragma once

#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_common
{
// Allocate one complete feedback frame before starting either side of the buffer.
struct StateFrame
{
  explicit StateFrame(std::size_t joint_count = 0)
  {
    joints.position.resize(joint_count);
    joints.velocity.resize(joint_count);
    joints.effort.resize(joint_count);
  }

  explicit StateFrame(const std::vector<std::string>& joint_names) : StateFrame(joint_names.size())
  {
    joints.name = joint_names;
  }

  std::uint64_t sequence{};
  std::chrono::steady_clock::time_point stamp{};
  sensor_msgs::msg::JointState joints;

  bool valid_joint(std::size_t i) const noexcept
  {
    return i < joints.position.size() && i < joints.velocity.size() && i < joints.effort.size() &&
           std::isfinite(joints.position[i]) && std::isfinite(joints.velocity[i]) && std::isfinite(joints.effort[i]);
  }

  bool has_joint_count(std::size_t count) const noexcept
  {
    return joints.position.size() == count && joints.velocity.size() == count && joints.effort.size() == count &&
           (joints.name.empty() || joints.name.size() == count);
  }

  // Keep names, frame IDs and exported addresses fixed when refreshing a snapshot.
  bool copy_values_from(const StateFrame& source) noexcept
  {
    const auto count = joints.position.size();
    if(!has_joint_count(count) || !source.has_joint_count(count) ||
       joints.header.frame_id != source.joints.header.frame_id ||
       (!joints.name.empty() && !source.joints.name.empty() && joints.name != source.joints.name))
    {
      return false;
    }
    sequence = source.sequence;
    stamp = source.stamp;
    joints.header.stamp = source.joints.header.stamp;
    std::copy(source.joints.position.begin(), source.joints.position.end(), joints.position.begin());
    std::copy(source.joints.velocity.begin(), source.joints.velocity.end(), joints.velocity.begin());
    std::copy(source.joints.effort.begin(), source.joints.effort.end(), joints.effort.begin());
    return true;
  }
};
}  // namespace robot_common
