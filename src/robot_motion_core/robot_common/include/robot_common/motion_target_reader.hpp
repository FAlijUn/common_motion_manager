#pragma once

#include <robot_common/motion_target.hpp>

#include <cstddef>
#include <memory>

namespace robot_common
{
// The control thread acquires one snapshot per cycle, shared by every consumer.
class MotionTargetReader
{
public:
  virtual ~MotionTargetReader() = default;
  virtual const std::vector<MotionTarget>& layout() const noexcept = 0;
  // Borrowed until the next cycle. Null if the group has no fresh command.
  virtual const MotionTarget* current_target(std::size_t index) const noexcept = 0;
};

// Injected before activation. The manager does not link against a concrete controller plugin.
class MotionTargetConsumer
{
public:
  virtual ~MotionTargetConsumer() = default;
  virtual void connect_motion_targets(std::shared_ptr<const MotionTargetReader> reader,
                                      const std::vector<std::string>& controllers) = 0;
};
}  // namespace robot_common
