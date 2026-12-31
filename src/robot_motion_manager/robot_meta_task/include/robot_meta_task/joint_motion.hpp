#pragma once

#include <robot_meta_task/task_resources.hpp>

#include <chrono>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace robot_meta_task
{
struct JointTarget
{
  std::string joint;
  double position{};
  double kp{};
  double kd{};
  double effort{};
  double velocity{};
};

struct JointGroupTarget
{
  std::string controller;
  std::vector<JointTarget> joints;
};

// One task-owned group. The connected resources must outlive the motion.
class JointMotion
{
public:
  JointMotion(TaskResources& resources, const JointGroupTarget& group,
              std::chrono::steady_clock::duration state_timeout = std::chrono::milliseconds(100));
  void capture_positions(std::span<JointTarget> targets) const;
  void command(std::span<const JointTarget> targets,
               std::optional<robot_common::ControlMode> control_mode = std::nullopt, double minimum_duration = 0.0);
  void clear();
  bool settled(std::span<const JointTarget> targets, double position_tolerance, double velocity_tolerance) const;

private:
  void check_connection() const;
  void check_targets(std::span<const JointTarget> targets) const;
  const robot_common::RobotState* feedback() const;

  TaskResources& resources_;
  std::size_t connection_version_;
  std::chrono::steady_clock::duration state_timeout_;
  robot_common::MotionTarget target_;
  std::vector<std::size_t> state_indices_;
};
}  // namespace robot_meta_task
