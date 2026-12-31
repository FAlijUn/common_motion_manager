#include "motion_target_buffer.hpp"

#include <robot_motion_hardware/joint_command.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace robot_controller_manager
{
MotionTargetBuffer::MotionTargetBuffer(const std::vector<ControllerInfo*>& active)
{
  Frame frame;
  for(const auto* info : active)
  {
    robot_common::MotionTarget layout{ info->name, {} };
    for(const auto& joint : info->target_joints)
    {
      layout.joints.push_back({ joint });
    }
    frame.groups.push_back({ false, layout });
    layout_.push_back(std::move(layout));
    bindings_.push_back({ info->command_timeout, info->supports_ruckig, info->jtc_duration });
  }
  buffer_.emplace(frame);
}

bool MotionTargetBuffer::publish(const std::vector<robot_common::MotionTarget>& targets)
{
  if(!open_.load() || targets.empty() || targets.size() > layout_.size())
  {
    return false;
  }
  auto& frame = buffer_->write_buffer();
  for(auto& group : frame.groups)
  {
    group.selected = false;
  }
  for(const auto& target : targets)
  {
    const auto it = std::find_if(layout_.begin(), layout_.end(),
                                 [&](const auto& group) { return group.controller == target.controller; });
    if(it == layout_.end() || target.joints.size() != it->joints.size())
    {
      return false;
    }
    const auto index = it - layout_.begin();
    auto& group = frame.groups[index];
    if(group.selected || !std::isfinite(target.minimum_duration) || target.minimum_duration < 0)
    {
      return false;
    }
    if(target.control_mode)
    {
      switch(*target.control_mode)
      {
        case robot_common::ControlMode::kDirect:
          break;
        case robot_common::ControlMode::kRuckig:
          if(!bindings_[index].supports_ruckig) return false;
          break;
        case robot_common::ControlMode::kJtc:
          if(target.minimum_duration == 0.0 && bindings_[index].jtc_duration <= 0.0) return false;
          break;
        default:
          return false;
      }
    }
    group.selected = true;
    group.target.control_mode = target.control_mode;
    group.target.minimum_duration = target.minimum_duration;
    for(std::size_t i = 0; i < target.joints.size(); ++i)
    {
      const auto& joint = target.joints[i];
      const robot_motion_hardware::JointCommand command{ joint.position, joint.velocity, joint.effort, joint.kp, joint.kd };
      if(joint.name != it->joints[i].name || !command.valid())
      {
        return false;
      }
      group.target.joints[i] = joint;
    }
  }
  frame.stamp = std::chrono::steady_clock::now();
  buffer_->publish();
  return open_.load();
}

void MotionTargetBuffer::acquire_pending() noexcept
{
  current_ = nullptr;
  // Replaying a previous frame would incorrectly refresh the controller watchdog.
  if(!open_.load() || !buffer_->try_acquire())
  {
    return;
  }
  const auto& frame = buffer_->read_buffer();
  const std::chrono::duration<double> age = std::chrono::steady_clock::now() - frame.stamp;
  for(std::size_t i = 0; i < frame.groups.size(); ++i)
  {
    if(frame.groups[i].selected && age.count() >= bindings_[i].timeout)
    {
      return;  // Reject the whole snapshot before writing any group.
    }
  }
  current_ = &frame;
}

const robot_common::MotionTarget* MotionTargetBuffer::current_target(std::size_t index) const noexcept
{
  if(!current_ || index >= current_->groups.size() || !current_->groups[index].selected)
  {
    return nullptr;
  }
  return &current_->groups[index].target;
}

void MotionTargetBuffer::close() noexcept
{
  open_ = false;
  current_ = nullptr;
}
}  // namespace robot_controller_manager
