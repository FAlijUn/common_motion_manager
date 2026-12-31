#pragma once

#include <robot_controller_manager/controller_info.hpp>

#include <robot_common/motion_target_reader.hpp>
#include <robot_common/triple_buffer.hpp>

#include <atomic>
#include <chrono>
#include <optional>
#include <vector>

namespace robot_controller_manager
{
class MotionTargetBuffer final : public robot_common::MotionTargetPublisher, public robot_common::MotionTargetReader
{
public:
  explicit MotionTargetBuffer(const std::vector<ControllerInfo*>& active);

  const std::vector<robot_common::MotionTarget>& layout() const noexcept override
  {
    return layout_;
  }
  bool publish(const std::vector<robot_common::MotionTarget>& targets) override;

  // Called once before updating any controller, even when there is no new publication.
  void acquire_pending() noexcept;
  const robot_common::MotionTarget* current_target(std::size_t index) const noexcept override;
  void close() noexcept;

private:
  struct Group
  {
    bool selected{};
    robot_common::MotionTarget target;
  };

  struct Frame
  {
    std::chrono::steady_clock::time_point stamp;
    std::vector<Group> groups;
  };

  struct Binding
  {
    double timeout;
    bool supports_ruckig;
    double jtc_duration;
  };

  std::vector<robot_common::MotionTarget> layout_;
  std::vector<Binding> bindings_;
  std::optional<robot_common::TripleBuffer<Frame>> buffer_;
  const Frame* current_{};
  std::atomic<bool> open_{ true };
};
}  // namespace robot_controller_manager
