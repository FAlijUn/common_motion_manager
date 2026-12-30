#pragma once

#include <robot_common/robot_state.hpp>

#include <algorithm>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace robot_common
{
// A single task thread acquires new snapshots on demand.
class RobotStateReader
{
public:
  virtual ~RobotStateReader() = default;

  const std::vector<std::string>& joint_names() const noexcept
  {
    return joint_names_;
  }

  // Resolve names during task setup and cache the indices for this reader.
  std::size_t joint_index(const std::string& name) const
  {
    return indices_.at(name);
  }

  // The caller owns the preallocated snapshot. Failed reads leave it unchanged.
  bool try_read(RobotState& output) noexcept
  {
    if(output.joints.size() != joint_names_.size())
    {
      return false;
    }
    const auto* frame = try_acquire();
    if(!frame || frame->joints.size() != joint_names_.size() ||
       !std::all_of(frame->joints.begin(), frame->joints.end(), [](const JointState& joint) { return joint.valid(); }))
    {
      return false;
    }
    output.sequence = frame->sequence;
    output.stamp = frame->stamp;
    std::copy(frame->joints.begin(), frame->joints.end(), output.joints.begin());
    return true;
  }

protected:
  explicit RobotStateReader(std::vector<std::string> joint_names) : joint_names_(std::move(joint_names))
  {
    indices_.reserve(joint_names_.size());
    for(std::size_t index = 0; index < joint_names_.size(); ++index)
    {
      const auto& name = joint_names_[index];
      if(name.empty() || !indices_.emplace(name, index).second)
      {
        throw std::invalid_argument("Empty or duplicate robot joint name: " + name);
      }
    }
  }

  // Return the latest unread frame, valid until the next acquisition, or nullptr.
  virtual const RobotState* try_acquire() noexcept = 0;

private:
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, std::size_t> indices_;
};
}  // namespace robot_common
