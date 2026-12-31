#pragma once

#include <robot_common/controller_switcher.hpp>
#include <robot_common/motion_target.hpp>
#include <robot_common/robot_state_reader.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace robot_meta_task
{
// Shared by the nodes of a behavior tree on one task thread.
class TaskResources
{
public:
  // Connect once per controller run, before ticking the tree.
  void connect_robot_state(std::shared_ptr<robot_common::RobotStateReader> reader);
  void connect_motion_targets(std::shared_ptr<robot_common::MotionTargetPublisher> publisher);
  // The host owns the switcher. Keeping task resources alive must not keep hardware running.
  void connect_controller_switcher(const std::shared_ptr<robot_common::ControllerSwitcher>& switcher);
  std::size_t connection_version() const noexcept
  {
    return connection_version_;
  }

  std::size_t joint_index(const std::string& name) const;
  const robot_common::MotionTarget& motion_target_layout(const std::string& controller) const;
  // Refresh on demand. The returned snapshot belongs to this task and may be stale.
  const robot_common::RobotState* read_state() noexcept;

  [[nodiscard]] robot_common::ControllerSwitchResult switch_controllers(
      const robot_common::ControllerSwitchRequest& request);
  [[nodiscard]] std::optional<robot_common::ControllerSwitchResult> switch_result(std::uint64_t request_id) const;

  // Nodes contribute complete groups. The host publishes once after the tick.
  void add_motion_target(const robot_common::MotionTarget& target);
  bool has_motion_targets() const noexcept { return pending_count_ != 0; }
  void zero_pending_targets();
  bool publish();
  void clear_motion_targets();
  void clear_motion_target(const std::string& controller);

private:
  std::size_t connection_version_{};
  std::shared_ptr<robot_common::RobotStateReader> reader_;
  robot_common::RobotState state_;
  bool has_state_{};
  std::shared_ptr<robot_common::MotionTargetPublisher> publisher_;
  std::weak_ptr<robot_common::ControllerSwitcher> switcher_;
  // Reuse nested joint/name storage for recurring groups. Only the active prefix is published.
  std::vector<robot_common::MotionTarget> pending_;
  std::size_t pending_count_{};
};
}  // namespace robot_meta_task
