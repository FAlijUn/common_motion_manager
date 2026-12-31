#include "robot_state_buffer.hpp"

#include <chrono>
#include <utility>

namespace robot_controller_manager
{
RobotStateBuffer::RobotStateBuffer(hardware_interface::ResourceManager& hardware, std::vector<std::string> names)
  : RobotStateReader(std::move(names)), buffer_(make_state())
{
  joints_.reserve(joint_names().size());
  for(const auto& name : joint_names())
  {
    joints_.push_back({ hardware.claim_state_interface(name + "/position"),
                        hardware.claim_state_interface(name + "/velocity"),
                        hardware.claim_state_interface(name + "/effort") });
  }
}

void RobotStateBuffer::publish()
{
  if(!open_.load())
  {
    return;
  }
  auto& frame = buffer_.write_buffer();
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    frame.joints.position[i] = joint.position.get_value();
    frame.joints.velocity[i] = joint.velocity.get_value();
    frame.joints.effort[i] = joint.effort.get_value();
  }
  // These identify a control-loop snapshot, independent of the device's sampling rate.
  frame.sequence = ++sequence_;
  frame.stamp = std::chrono::steady_clock::now();
  buffer_.publish();
}

const robot_common::RobotState* RobotStateBuffer::try_acquire() noexcept
{
  return open_.load() && buffer_.try_acquire() ? &buffer_.read_buffer() : nullptr;
}

void RobotStateBuffer::close() noexcept
{
  open_ = false;
  joints_.clear();
}
}  // namespace robot_controller_manager
