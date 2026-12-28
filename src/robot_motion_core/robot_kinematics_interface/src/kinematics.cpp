#include <robot_kinematics_interface/kinematics.hpp>

#include <algorithm>
#include <set>
#include <stdexcept>
#include <utility>

namespace robot_kinematics_interface
{
KinematicsInterface::KinematicsInterface(std::vector<std::string> joints, std::vector<std::string> default_frames,
                                         KinematicsSelection selection)
  : joints_(std::move(joints)), selection_(std::move(selection))
{
  if(selection_.active_joints.empty())
  {
    selection_.active_joints = joints_;
  }
  if(selection_.tool_frames.empty())
  {
    std::sort(default_frames.begin(), default_frames.end());
    selection_.tool_frames = std::move(default_frames);
  }
  std::set<std::string> seen;
  for(const auto& name : selection_.active_joints)
  {
    const auto it = std::find(joints_.begin(), joints_.end(), name);
    if(it == joints_.end() || !seen.insert(name).second)
    {
      throw std::invalid_argument("Unknown or duplicate active joint: " + name);
    }
    active_indices_.push_back(it - joints_.begin());
  }
  seen.clear();
  for(const auto& name : selection_.tool_frames)
  {
    if(!seen.insert(name).second)
    {
      throw std::invalid_argument("Duplicate TCP: " + name);
    }
  }
  frames_.resize(selection_.tool_frames.size());
  for(auto& frame : frames_)
  {
    frame.jacobian.resize(6, active_indices_.size());
  }
}

std::span<const FrameKinematics> KinematicsInterface::evaluate(Eigen::Ref<const Eigen::VectorXd> q)
{
  if(q.size() != static_cast<Eigen::Index>(joints_.size()) || !q.allFinite())
  {
    throw std::invalid_argument("Expected a finite position for each full_joint_names() entry");
  }
  compute(q, frames_);
  return frames_;
}
}  // namespace robot_kinematics_interface
