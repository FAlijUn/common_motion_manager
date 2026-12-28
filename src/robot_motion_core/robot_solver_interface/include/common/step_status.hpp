#pragma once

namespace robot_solver_interface
{
enum class StepStatus
{
  success,
  infeasible,
  invalid_input,
  numerical_failure,
  not_implemented
};
}  // namespace robot_solver_interface
