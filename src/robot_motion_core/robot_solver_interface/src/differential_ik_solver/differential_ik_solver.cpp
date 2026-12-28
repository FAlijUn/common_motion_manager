#include <differential_ik_solver/differential_ik_solver.hpp>
#include <differential_ik_solver/moveit/moveit_differential_ik.hpp>

namespace robot_solver_interface
{
std::unique_ptr<DifferentialIkSolver> make_differential_ik_solver(std::string_view strategy)
{
  return moveit::make_differential_ik_solver(strategy);
}
}  // namespace robot_solver_interface
