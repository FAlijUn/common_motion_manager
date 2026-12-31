#include <robot_meta_task/joint_motion.hpp>

#include <cmath>
#include <stdexcept>

namespace robot_meta_task
{
JointMotion::JointMotion(TaskResources& resources, const JointGroupTarget& group,
                         std::chrono::steady_clock::duration state_timeout)
  : resources_(resources)
  , connection_version_(resources.connection_version())
  , state_timeout_(state_timeout)
  , target_(resources.motion_target_layout(group.controller))
{
  if(group.controller.empty() || group.joints.empty() || state_timeout_ <= std::chrono::steady_clock::duration::zero())
  {
    throw std::invalid_argument("Missing controller, empty joint group or invalid state timeout");
  }
  check_targets(group.joints);
  state_indices_.reserve(group.joints.size());
  for(const auto& joint : group.joints)
  {
    state_indices_.push_back(resources_.joint_index(joint.joint));
  }
}

void JointMotion::check_connection() const
{
  if(resources_.connection_version() != connection_version_)
  {
    throw std::logic_error("Recreate JointMotion after reconnecting task resources");
  }
}

void JointMotion::check_targets(std::span<const JointTarget> targets) const
{
  check_connection();
  if(targets.size() != target_.joints.size())
  {
    throw std::invalid_argument("Incomplete joint group command");
  }
  for(std::size_t i = 0; i < targets.size(); ++i)
  {
    const auto& target = targets[i];
    if(!std::isfinite(target.position) || !std::isfinite(target.velocity) || !std::isfinite(target.effort) ||
       !std::isfinite(target.kp) || target.kp < 0 || !std::isfinite(target.kd) || target.kd < 0)
    {
      throw std::invalid_argument("Invalid joint command for " + target.joint);
    }
    if(target.joint != target_.joints[i].name)
    {
      throw std::invalid_argument("Expected joint " + target_.joints[i].name + " in controller order");
    }
  }
}

const robot_common::RobotState* JointMotion::feedback() const
{
  const auto* state = resources_.read_state();
  return state && !state->is_stale(state_timeout_) ? state : nullptr;
}

void JointMotion::capture_positions(std::span<JointTarget> targets) const
{
  check_targets(targets);
  const auto* state = feedback();
  if(!state)
  {
    throw std::runtime_error("Missing or stale feedback for " + target_.controller);
  }
  for(std::size_t i = 0; i < targets.size(); ++i)
  {
    targets[i].position = state->joints.position[state_indices_[i]];
    targets[i].velocity = 0;
    targets[i].effort = 0;
  }
}

void JointMotion::command(std::span<const JointTarget> targets, std::optional<robot_common::ControlMode> control_mode,
                          double minimum_duration)
{
  check_targets(targets);
  target_.control_mode = control_mode;
  target_.minimum_duration = minimum_duration;
  for(std::size_t i = 0; i < targets.size(); ++i)
  {
    auto& command = target_.joints[i];
    const auto& target = targets[i];
    command.position = target.position;
    command.velocity = target.velocity;
    command.effort = target.effort;
    command.kp = target.kp;
    command.kd = target.kd;
  }
  resources_.add_motion_target(target_);
}

void JointMotion::clear()
{
  check_connection();
  target_.control_mode = robot_common::ControlMode::kDirect;
  target_.minimum_duration = 0.0;
  for(auto& command : target_.joints)
  {
    command.position = command.velocity = command.effort = command.kp = command.kd = 0.0;
  }
  // A cancellation may follow a command in the same tick. Preserve other groups.
  resources_.clear_motion_target(target_.controller);
  resources_.add_motion_target(target_);
}

bool JointMotion::settled(std::span<const JointTarget> targets, double position_tolerance,
                          double velocity_tolerance) const
{
  check_targets(targets);
  if(!std::isfinite(position_tolerance) || position_tolerance < 0 || !std::isfinite(velocity_tolerance) ||
     velocity_tolerance < 0)
  {
    throw std::invalid_argument("Invalid joint settling tolerance");
  }
  const auto* state = feedback();
  if(!state)
  {
    return false;
  }
  for(std::size_t i = 0; i < targets.size(); ++i)
  {
    const auto index = state_indices_[i];
    if(std::abs(state->joints.position[index] - targets[i].position) > position_tolerance ||
       std::abs(state->joints.velocity[index] - targets[i].velocity) > velocity_tolerance)
    {
      return false;
    }
  }
  return true;
}
}  // namespace robot_meta_task
