#include <robot_meta_task/joint_motion.hpp>

#include <cmath>
#include <stdexcept>

namespace robot_meta_task
{
JointMotion::JointMotion(hardware_interface::ResourceManager& hardware, const JointGroupTarget& group)
{
  if(group.controller.empty() || group.joints.empty())
  {
    throw std::invalid_argument("Missing controller or empty joint group");
  }
  joints_.reserve(group.joints.size());
  for(const auto& target : group.joints)
  {
    const auto prefix = group.controller + "/" + target.joint + "/";
    joints_.push_back(
        { target.joint, hardware.claim_state_interface(target.joint + "/position"),
          hardware.claim_state_interface(target.joint + "/velocity"),
          hardware.claim_command_interface(prefix + "position"), hardware.claim_command_interface(prefix + "velocity"),
          hardware.claim_command_interface(prefix + "effort"), hardware.claim_command_interface(prefix + "kp"),
          hardware.claim_command_interface(prefix + "kd") });
  }
}

void JointMotion::check_targets(std::span<const JointTarget> targets) const
{
  if(targets.size() != joints_.size())
  {
    throw std::invalid_argument("Incomplete joint group command");
  }
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& target = targets[i];
    if(!std::isfinite(target.position) || !std::isfinite(target.velocity) || !std::isfinite(target.effort) ||
       !std::isfinite(target.kp) || target.kp < 0 || !std::isfinite(target.kd) || target.kd < 0)
    {
      throw std::invalid_argument("Invalid joint command for " + target.joint);
    }
    if(target.joint != joints_[i].name)
    {
      throw std::invalid_argument("Expected joint " + joints_[i].name + " in controller order");
    }
  }
}

void JointMotion::capture_positions(std::span<JointTarget> targets) const
{
  check_targets(targets);
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const double position = joints_[i].position.get_value();
    if(!std::isfinite(position))
    {
      throw std::runtime_error("Non-finite feedback for " + joints_[i].name);
    }
    targets[i].position = position;
    targets[i].velocity = 0;
    targets[i].effort = 0;
  }
}

void JointMotion::command(std::span<const JointTarget> targets)
{
  check_targets(targets);
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto& joint = joints_[i];
    const auto& target = targets[i];
    joint.q.set_value(target.position);
    joint.dq.set_value(target.velocity);
    joint.effort.set_value(target.effort);
    joint.kp.set_value(target.kp);
    joint.kd.set_value(target.kd);
  }
}

void JointMotion::clear()
{
  for(auto& joint : joints_)
  {
    joint.q.set_value(0.0);
    joint.dq.set_value(0.0);
    joint.effort.set_value(0.0);
    joint.kp.set_value(0.0);
    joint.kd.set_value(0.0);
  }
}

bool JointMotion::settled(std::span<const JointTarget> targets, double position_tolerance,
                          double velocity_tolerance) const
{
  check_targets(targets);
  bool reached = true;
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    const double position = joint.position.get_value();
    const double velocity = joint.velocity.get_value();
    if(!std::isfinite(position) || !std::isfinite(velocity))
    {
      throw std::runtime_error("Non-finite feedback for " + joint.name);
    }
    if(std::abs(position - targets[i].position) > position_tolerance ||
       std::abs(velocity - targets[i].velocity) > velocity_tolerance)
    {
      reached = false;
    }
  }
  return reached;
}
}  // namespace robot_meta_task
