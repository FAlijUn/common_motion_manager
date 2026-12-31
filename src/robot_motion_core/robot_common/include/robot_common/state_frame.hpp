#pragma once

#include <sensor_msgs/msg/imu.hpp>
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

  StateFrame(const std::vector<std::string>& joint_names, const std::vector<std::string>& imu_frames)
    : StateFrame(joint_names.size())
  {
    joints.name = joint_names;
    imus.resize(imu_frames.size());
    for(std::size_t i = 0; i < imus.size(); ++i)
    {
      auto& imu = imus[i];
      imu.header.frame_id = imu_frames[i];
      // A configured sensor has no measurements until its producer supplies them.
      imu.orientation_covariance[0] = -1.0;
      imu.angular_velocity_covariance[0] = -1.0;
      imu.linear_acceleration_covariance[0] = -1.0;
    }
  }

  std::uint64_t sequence{};
  std::chrono::steady_clock::time_point stamp{};
  sensor_msgs::msg::JointState joints;
  std::vector<sensor_msgs::msg::Imu> imus;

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
    if(!has_joint_count(count) || !source.has_joint_count(count) || imus.size() != source.imus.size() ||
       joints.header.frame_id != source.joints.header.frame_id ||
       (!joints.name.empty() && !source.joints.name.empty() && joints.name != source.joints.name))
    {
      return false;
    }
    for(std::size_t i = 0; i < imus.size(); ++i)
    {
      if(imus[i].header.frame_id != source.imus[i].header.frame_id)
      {
        return false;
      }
    }
    sequence = source.sequence;
    stamp = source.stamp;
    joints.header.stamp = source.joints.header.stamp;
    std::copy(source.joints.position.begin(), source.joints.position.end(), joints.position.begin());
    std::copy(source.joints.velocity.begin(), source.joints.velocity.end(), joints.velocity.begin());
    std::copy(source.joints.effort.begin(), source.joints.effort.end(), joints.effort.begin());
    for(std::size_t i = 0; i < imus.size(); ++i)
    {
      const auto& sample = source.imus[i];
      auto& imu = imus[i];
      imu.header.stamp = sample.header.stamp;
      imu.orientation = sample.orientation;
      imu.angular_velocity = sample.angular_velocity;
      imu.linear_acceleration = sample.linear_acceleration;
      imu.orientation_covariance = sample.orientation_covariance;
      imu.angular_velocity_covariance = sample.angular_velocity_covariance;
      imu.linear_acceleration_covariance = sample.linear_acceleration_covariance;
    }
    return true;
  }
};
}  // namespace robot_common
