#pragma once
#include <differential_ik_solver/differential_ik_solver.hpp>

namespace robot_solver_interface::moveit
{
std::unique_ptr<DifferentialIkSolver> make_differential_ik_solver(std::string_view strategy);
}  // namespace robot_solver_interface::moveit
