#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_task.hpp>

namespace robot_solver_interface::moveit
{
// Each task contributes 0.5 * weight * ||A * velocity - b||^2 at its own priority.
struct LinearizedTask
{
  Eigen::MatrixXd A;
  Eigen::VectorXd b;
  double weight;
  std::size_t priority;
};

// One kinematics evaluation per snapshot. Reuse the caller's output storage across steps.
void linearize_tasks(MobileManipulatorWbcModel& model, const MobileManipulatorWbcState& state,
                     std::span<const MobileManipulatorWbcTask> tasks, std::span<LinearizedTask> output,
                     std::span<const double> reference = {});
}  // namespace robot_solver_interface::moveit
