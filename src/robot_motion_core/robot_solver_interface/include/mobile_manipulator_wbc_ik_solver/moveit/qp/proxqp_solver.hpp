#pragma once

#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.hpp>

namespace robot_solver_interface::moveit
{
class ProxQpSolver final : public QpSolver
{
public:
  struct Settings
  {
    double eps_abs;
    double eps_rel;
    int max_iter;
    bool warm_start;
    bool verbose;
  };

  explicit ProxQpSolver(Settings settings);
  ~ProxQpSolver() override;
  void initialize(Eigen::Index variables, Eigen::Index equalities, Eigen::Index inequalities) override;
  const QpResult& solve(const QpProblem& problem) override;
  void reset() override;

private:
  struct Workspace;
  Settings settings_;
  std::unique_ptr<Workspace> workspace_;
  QpResult result_;
};
}  // namespace robot_solver_interface::moveit
