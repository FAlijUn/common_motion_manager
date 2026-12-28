#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>

namespace robot_solver_interface::moveit
{
class MobileManipulatorWbcHybridIkSolver final : public MobileManipulatorWbcIkSolver
{
public:
  MobileManipulatorWbcIkResult step(MobileManipulatorWbcModel&, const MobileManipulatorWbcIkRequest&) override;
};
}  // namespace robot_solver_interface::moveit
