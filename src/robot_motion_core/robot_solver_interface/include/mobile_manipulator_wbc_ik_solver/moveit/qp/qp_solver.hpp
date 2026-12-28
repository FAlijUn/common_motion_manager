#pragma once

#include <common/step_status.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_problem_builder.hpp>

#include <filesystem>
#include <functional>
#include <memory>

namespace robot_solver_interface::moveit
{
struct QpResult
{
  StepStatus status{ StepStatus::invalid_input };
  Eigen::VectorXd solution;  // Empty unless the problem was solved successfully.
  Eigen::Index iterations{ 0 };
  double primal_residual{ 0. };
  double dual_residual{ 0. };
  bool warm_started{ false };
};

// One instance per independent QP sequence (e.g. per HQP level).
class QpSolver
{
public:
  virtual ~QpSolver() = default;
  // Initialize before solving and whenever the dimensions change.
  virtual void initialize(Eigen::Index variables, Eigen::Index equalities, Eigen::Index inequalities) = 0;
  // The returned result is borrowed until the next solve, reset or initialize.
  virtual const QpResult& solve(const QpProblem& problem) = 0;
  // Discard solution history while keeping the allocated workspace.
  virtual void reset() = 0;
};

// Capture one configuration at setup and create independent workspaces for each HQP level.
using QpSolverFactory = std::function<std::unique_ptr<QpSolver>()>;
QpSolverFactory make_qp_solver_factory(const std::filesystem::path& config_path = {});
// An empty path selects the package preset.
std::unique_ptr<QpSolver> make_qp_solver(const std::filesystem::path& config_path = {});
}  // namespace robot_solver_interface::moveit
