#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/task/linearize_tasks.hpp>

#include <vector>

namespace robot_solver_interface::moveit
{
std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view strategy);

namespace detail
{
inline constexpr double constraint_tolerance = 1.e-5;

// All priority levels share the same evaluated model and hard constraints.
StepStatus linearize_request(MobileManipulatorWbcModel& model, const MobileManipulatorWbcIkRequest& request,
                             std::vector<LinearizedTask>& tasks, MobileManipulatorWbcVelocityConstraint& bounds);

// Check and correct solver residuals before locking a task or integrating the final command.
bool checked_velocity(const MobileManipulatorWbcVelocityConstraint& bounds, const Eigen::VectorXd& velocity,
                      Eigen::VectorXd& command);

MobileManipulatorWbcIkResult integrate_solution(const MobileManipulatorWbcModel& model,
                                                const MobileManipulatorWbcIkRequest& request,
                                                const MobileManipulatorWbcVelocityConstraint& bounds,
                                                const Eigen::VectorXd& velocity);
}  // namespace detail
}  // namespace robot_solver_interface::moveit
