#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hybrid_ik_solver.hpp>

namespace robot_solver_interface::moveit
{
MobileManipulatorWbcIkResult MobileManipulatorWbcHybridIkSolver::step(MobileManipulatorWbcModel&,
                                                                      const MobileManipulatorWbcIkRequest&)
{
  return { StepStatus::not_implemented, {}, {} };
}
}  // namespace robot_solver_interface::moveit
