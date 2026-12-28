#pragma once

#include <robot_config/controller_config.hpp>
#include <robot_motion_hardware/joint_command.hpp>

#include <memory>
#include <span>
#include <vector>

namespace robot_controllers
{
struct JointMotionState
{
  double position{};
  double velocity{};
  double acceleration{};
};

// One synchronized segment per joint group. The caller seeds the first state from hardware.
class TrajectoryGenerator
{
public:
  virtual ~TrajectoryGenerator() = default;
  static std::unique_ptr<TrajectoryGenerator> create(const robot_config::ControllerConfig& config);

  void reset();
  bool update(double period, std::span<const robot_motion_hardware::JointCommand> targets,
              std::span<JointMotionState> state);

protected:
  explicit TrajectoryGenerator(std::size_t dof);
  virtual double plan(std::span<const JointMotionState> start, std::span<const JointMotionState> goal) = 0;
  virtual void sample(double elapsed, std::span<JointMotionState> state) = 0;

private:
  std::vector<JointMotionState> goal_;
  double duration_{};
  double elapsed_{};
  bool planned_{ false };
};
}  // namespace robot_controllers
