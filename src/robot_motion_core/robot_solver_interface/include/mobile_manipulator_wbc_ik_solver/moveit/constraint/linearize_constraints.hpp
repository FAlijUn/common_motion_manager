#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>

namespace robot_solver_interface::moveit
{
// Call after evaluating request.state (e.g. via linearize_tasks). Reuses the same snapshot without FK.
// Rows: active velocity bounds, root x/y position bounds for a mobile base, then request.constraints.
// The caller owns output storage. Use the result only on success.
StepStatus linearize_constraints(const MobileManipulatorWbcModel& model, const MobileManipulatorWbcIkRequest& request,
                                 MobileManipulatorWbcVelocityConstraint& output);
}  // namespace robot_solver_interface::moveit
