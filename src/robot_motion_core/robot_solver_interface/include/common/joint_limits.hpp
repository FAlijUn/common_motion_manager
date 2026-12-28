#pragma once

#include <Eigen/Core>

namespace robot_solver_interface
{
struct JointLimits
{
  // Active joint order. Signed bounds in rad or m and corresponding time derivatives.
  Eigen::VectorXd q_min, q_max, dq_min, dq_max, ddq_min, ddq_max;
  // Symmetric command-only reserve; empty for callers using the full model range.
  Eigen::VectorXd command_margin{};

  bool valid_command_margin() const
  {
    return command_margin.size() == 0 ||
           (command_margin.size() == q_min.size() && command_margin.allFinite() &&
            (command_margin.array() >= 0.).all() &&
            ((command_margin.array() == 0.) || (2. * command_margin.array() < q_max.array() - q_min.array())).all());
  }

  // Intersect an already hard-bounded interval. A reference in the reserve
  // may hold or retreat; never demand an instantaneous jump back inside.
  void constrain_command(const Eigen::VectorXd& reference, Eigen::Ref<Eigen::VectorXd> lower,
                         Eigen::Ref<Eigen::VectorXd> upper) const
  {
    if(command_margin.size() == 0)
    {
      return;
    }
    lower = lower.cwiseMax((q_min + command_margin).cwiseMin(reference));
    upper = upper.cwiseMin((q_max - command_margin).cwiseMax(reference));
  }
};
}  // namespace robot_solver_interface
