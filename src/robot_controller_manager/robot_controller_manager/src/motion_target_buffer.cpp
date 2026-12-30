#include "motion_target_buffer.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robot_controller_manager
{
MotionTargetBuffer::MotionTargetBuffer(hardware_interface::ResourceManager& hardware,
                                       const std::vector<ControllerInfo*>& active)
{
  Frame frame;
  for(const auto* info : active)
  {
    if(info->target_joints.empty())
    {
      continue;
    }
    // A higher-level controller already owns this group. Never compete for part of its inputs.
    const auto& keys = info->reference_interfaces;
    if(std::any_of(keys.begin(), keys.end(),
                   [&](const auto& key) { return hardware.command_interface_is_claimed(key); }))
    {
      continue;
    }
    if(keys.size() != info->target_joints.size() * robot_motion_hardware::kCommandFields.size())
    {
      throw std::runtime_error("Incomplete joint references for " + info->name);
    }
    robot_common::MotionTarget layout{ info->name, {} };
    Binding binding{ info->command_timeout, {} };
    binding.references.reserve(keys.size());
    for(const auto& joint : info->target_joints)
    {
      layout.joints.push_back({ joint });
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        const auto key = info->name + "/" + joint + "/" + field.name;
        if(keys[binding.references.size()] != key)
        {
          throw std::runtime_error("Expected joint reference " + key);
        }
        binding.references.push_back(hardware.claim_command_interface(key));
      }
    }
    frame.groups.emplace_back().commands.resize(layout.joints.size());
    layout_.push_back(std::move(layout));
    bindings_.push_back(std::move(binding));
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
    auto& group = frame.groups[it - layout_.begin()];
    if(group.selected)
    {
      return false;
    }
    group.selected = true;
    for(std::size_t i = 0; i < target.joints.size(); ++i)
    {
      const auto& joint = target.joints[i];
      auto& command = group.commands[i];
      command = { joint.position, joint.velocity, joint.effort, joint.kp, joint.kd };
      if(joint.name != it->joints[i].name || !command.valid())
      {
        return false;
      }
    }
  }
  frame.stamp = std::chrono::steady_clock::now();
  buffer_->publish();
  return open_.load();
}

void MotionTargetBuffer::apply_pending()
{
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
  for(std::size_t i = 0; i < frame.groups.size(); ++i)
  {
    const auto& group = frame.groups[i];
    if(!group.selected)
    {
      continue;
    }
    auto& references = bindings_[i].references;
    std::size_t index = 0;
    for(const auto& command : group.commands)
    {
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        references[index++].set_value(command.*field.value);
      }
    }
  }
}

void MotionTargetBuffer::close() noexcept
{
  open_ = false;
  bindings_.clear();
}
}  // namespace robot_controller_manager
