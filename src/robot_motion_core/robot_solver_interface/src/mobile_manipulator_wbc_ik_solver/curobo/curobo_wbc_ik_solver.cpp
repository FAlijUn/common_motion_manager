#include <mobile_manipulator_wbc_ik_solver/curobo/curobo_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.hpp>

#include <stdexcept>
#include <string>

namespace robot_solver_interface::curobo
{
std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view strategy)
{
  // The cuRobo scene runs in the collision worker. Both profiles share the CPU QP solvers.
  if(strategy == "wqp" || strategy == "hqp")
  {
    return moveit::make_mobile_manipulator_wbc_ik_solver(strategy);
  }
  throw std::invalid_argument("Unsupported cuRobo WBC strategy '" + std::string(strategy) + "'. Expected wqp or hqp");
}
}  // namespace robot_solver_interface::curobo
