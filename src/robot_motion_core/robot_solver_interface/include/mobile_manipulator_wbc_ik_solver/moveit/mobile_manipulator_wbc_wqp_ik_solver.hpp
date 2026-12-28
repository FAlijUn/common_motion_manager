#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.hpp>

#include <array>
#include <vector>

namespace robot_solver_interface::moveit
{
class MobileManipulatorWbcWqpIkSolver final : public MobileManipulatorWbcIkSolver
{
public:
  explicit MobileManipulatorWbcWqpIkSolver(std::unique_ptr<QpSolver> solver = make_qp_solver());
  void reset() override;
  MobileManipulatorWbcIkResult step(MobileManipulatorWbcModel& model,
                                    const MobileManipulatorWbcIkRequest& request) override;

private:
  std::unique_ptr<QpSolver> solver_;
  QpProblemBuilder builder_;
  std::vector<LinearizedTask> tasks_;
  MobileManipulatorWbcVelocityConstraint bounds_;
  std::array<Eigen::Index, 3> dimensions_{};
};
}  // namespace robot_solver_interface::moveit
