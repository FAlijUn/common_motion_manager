#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>

namespace robot_solver_interface::curobo
{
std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view strategy);
}  // namespace robot_solver_interface::curobo
