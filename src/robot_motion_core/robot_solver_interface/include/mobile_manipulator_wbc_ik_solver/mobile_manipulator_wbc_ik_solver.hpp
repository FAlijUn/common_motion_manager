#pragma once

#include <common/step_status.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_constraint.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_task.hpp>

#include <memory>
#include <span>
#include <string_view>

namespace robot_solver_interface
{
struct WbcCommandReference
{
  bool enabled{ false };
  double max_joint_lead{ .07 };
  double tracking_error_stop{ .20 };
  double max_gap_s{ .05 };

  bool valid() const;
};

WbcCommandReference whole_body_tracking_command_reference();

// The caller owns the state, limits and task data for the duration of step().
struct MobileManipulatorWbcIkRequest
{
  const MobileManipulatorWbcState& state;
  const JointLimits& limits;  // Active order. Base velocity and acceleration bounds use body axes.
  double dt_seconds;
  std::span<const MobileManipulatorWbcTask> tasks;
  std::span<const MobileManipulatorWbcVelocityConstraint> constraints{};
  // Last accepted velocity_cmd in active order. Empty starts a new sequence from measured velocity.
  Eigen::VectorXd velocity_last_accepted{};
  WbcCommandReference command_reference{};
  // Active order, empty on reset. The measured state remains unchanged. Base entries are ignored.
  Eigen::VectorXd position_last_accepted{};
};

struct MobileManipulatorWbcIkResult
{
  StepStatus status{ StepStatus::invalid_input };
  // Valid on success. Both vectors follow the model's active order.
  Eigen::VectorXd q_cmd;         // Integrated URDF coordinates, including root-frame base x/y.
  Eigen::VectorXd velocity_cmd;  // Same convention as MobileManipulatorWbcModel::velocity().
};

class MobileManipulatorWbcIkSolver
{
public:
  virtual ~MobileManipulatorWbcIkSolver() = default;
  // Clear numerical history when restarting or changing control groups.
  virtual void reset()
  {
  }
  virtual MobileManipulatorWbcIkResult step(MobileManipulatorWbcModel& model,
                                            const MobileManipulatorWbcIkRequest& request) = 0;
};

// Select once during configuration. Pass robot.motion_backend and the task's strategy.
// Both backends solve WQP/HQP on the CPU. The task owns the backend-specific collision scene.
std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view backend,
                                                                                    std::string_view strategy);
}  // namespace robot_solver_interface
