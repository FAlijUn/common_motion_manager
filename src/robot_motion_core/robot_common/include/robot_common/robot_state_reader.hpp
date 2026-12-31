#pragma once

#include <robot_common/robot_state.hpp>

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

  // Allocate the caller's storage once when connecting to this reader.
  RobotState make_state() const
  {
    return RobotState(joint_names_);
  }

  // Failed reads leave the last good snapshot intact.
  bool try_read(RobotState& output) noexcept
  {
    if(!matches_layout(output))
    {
      return false;
    }
    const auto* frame = try_acquire();
    if(!frame || !matches_layout(*frame))
    {
      return false;
    }
    for(std::size_t i = 0; i < joint_names_.size(); ++i)
    {
      if(!frame->valid_joint(i))
      {
        return false;
      }
    }
    return output.copy_values_from(*frame);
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
  bool matches_layout(const RobotState& state) const noexcept
  {
    return state.has_joint_count(joint_names_.size()) &&
           (state.joints.name.empty() || state.joints.name == joint_names_);
  }

  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, std::size_t> indices_;
};
}  // namespace robot_common
