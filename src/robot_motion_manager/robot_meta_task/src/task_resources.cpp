#include <robot_meta_task/task_resources.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robot_meta_task
{
void TaskResources::connect_controller_switcher(const std::shared_ptr<robot_common::ControllerSwitcher>& switcher)
{
  switcher_ = switcher;
  ++connection_version_;
}

robot_common::ControllerSwitchResult TaskResources::switch_controllers(
    const robot_common::ControllerSwitchRequest& request)
{
  if(auto switcher = switcher_.lock())
  {
    return switcher->switch_controllers(request);
  }
  return { 0, robot_common::ControllerSwitchStatus::kFailed, "Controller switcher is not connected" };
}

std::optional<robot_common::ControllerSwitchResult> TaskResources::switch_result(std::uint64_t request_id) const
{
  if(auto switcher = switcher_.lock())
  {
    return switcher->switch_result(request_id);
  }
  return std::nullopt;
}

void TaskResources::connect_robot_state(std::shared_ptr<robot_common::RobotStateReader> reader)
{
  state_ = reader ? reader->make_state() : robot_common::RobotState{};
  reader_ = std::move(reader);
  has_state_ = false;
  clear_motion_targets();
  ++connection_version_;
}

std::size_t TaskResources::joint_index(const std::string& name) const
{
  if(!reader_)
  {
    throw std::logic_error("Robot state reader is not connected");
  }
  return reader_->joint_index(name);
}

const robot_common::RobotState* TaskResources::read_state() noexcept
{
  if(reader_ && reader_->try_read(state_))
  {
    has_state_ = true;
  }
  return has_state_ ? &state_ : nullptr;
}

void TaskResources::connect_motion_targets(std::shared_ptr<robot_common::MotionTargetPublisher> publisher)
{
  clear_motion_targets();
  publisher_ = std::move(publisher);
  ++connection_version_;
  pending_ = publisher_ ? publisher_->layout() : std::vector<robot_common::MotionTarget>{};
}

const robot_common::MotionTarget& TaskResources::motion_target_layout(const std::string& controller) const
{
  if(!publisher_)
  {
    throw std::logic_error("Motion target publisher is not connected");
  }
  const auto& layout = publisher_->layout();
  const auto group =
      std::find_if(layout.begin(), layout.end(), [&](const auto& target) { return target.controller == controller; });
  if(group == layout.end())
  {
    throw std::invalid_argument("Controller unavailable for task commands: " + controller);
  }
  return *group;
}

void TaskResources::add_motion_target(const robot_common::MotionTarget& target)
{
  if(pending_count_ == pending_.size())
  {
    pending_.push_back(target);
  }
  else
  {
    pending_[pending_count_] = target;
  }
  ++pending_count_;
}

void TaskResources::zero_pending_targets()
{
  for(std::size_t i = 0; i < pending_count_; ++i)
  {
    pending_[i].control_mode = robot_common::ControlMode::kDirect;
    pending_[i].minimum_duration = 0.0;
    for(auto& joint : pending_[i].joints)
    {
      joint.position = joint.velocity = joint.effort = joint.kp = joint.kd = 0.0;
    }
  }
}

bool TaskResources::publish()
{
  if(pending_count_ == 0)
  {
    return false;
  }
  pending_.resize(pending_count_);
  clear_motion_targets();
  return publisher_ && publisher_->publish(pending_);
}

void TaskResources::clear_motion_targets()
{
  pending_count_ = 0;
}

void TaskResources::clear_motion_target(const std::string& controller)
{
  const auto end = std::remove_if(pending_.begin(), pending_.begin() + pending_count_,
                                  [&](const auto& target) { return target.controller == controller; });
  pending_count_ = end - pending_.begin();
}
}  // namespace robot_meta_task
