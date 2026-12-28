#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.hpp>

#include <Eigen/QR>
#include <array>
#include <vector>

namespace robot_solver_interface::moveit
{
class MobileManipulatorWbcHqpIkSolver final : public MobileManipulatorWbcIkSolver
{
public:
  explicit MobileManipulatorWbcHqpIkSolver(QpSolverFactory factory = make_qp_solver_factory());
  void reset() override;
  MobileManipulatorWbcIkResult step(MobileManipulatorWbcModel& model,
                                    const MobileManipulatorWbcIkRequest& request) override;

private:
  struct Level
  {
    std::size_t priority{};
    std::unique_ptr<QpSolver> solver;
    QpProblemBuilder builder;
    std::array<Eigen::Index, 3> dimensions{};
    Eigen::VectorXd velocity;
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr;
    Eigen::MatrixXd basis, product;
    QpProblem reduced;

    StepStatus solve(const QpProblem& problem, const Eigen::VectorXd* previous);
  };

  void prepare_levels();
  StepStatus solve_levels();

  QpSolverFactory factory_;
  std::vector<Level> levels_;
  std::vector<std::size_t> priorities_;
  std::vector<LinearizedTask> tasks_;
  MobileManipulatorWbcVelocityConstraint bounds_;
};
}  // namespace robot_solver_interface::moveit
