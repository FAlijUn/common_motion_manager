#pragma once

#include <robot_controller_manager/controller_info.hpp>

#include <hardware_interface/resource_manager.hpp>
#include <robot_common/motion_target.hpp>
#include <robot_common/triple_buffer.hpp>
#include <robot_motion_hardware/joint_command.hpp>

#include <atomic>
#include <chrono>
#include <optional>
#include <vector>

namespace robot_controller_manager
{
class MotionTargetBuffer final : public robot_common::MotionTargetPublisher
{
public:
  MotionTargetBuffer(hardware_interface::ResourceManager& hardware, const std::vector<ControllerInfo*>& active);

  const std::vector<robot_common::MotionTarget>& layout() const noexcept override
  {
    return layout_;
  }
  bool publish(const std::vector<robot_common::MotionTarget>& targets) override;

  // Consumer only. No reference handles are accessed from the task thread.
  void apply_pending();
  void close() noexcept;

private:
  struct Group
  {
    bool selected{};
    std::optional<robot_common::ControlMode> control_mode;
    double minimum_duration{};
    std::vector<robot_motion_hardware::JointCommand> commands;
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
    std::vector<hardware_interface::LoanedCommandInterface> references;
  };

  std::vector<robot_common::MotionTarget> layout_;
  std::vector<Binding> bindings_;
  std::optional<robot_common::TripleBuffer<Frame>> buffer_;
  std::atomic<bool> open_{ true };
};
}  // namespace robot_controller_manager
