#pragma once
#include <Eigen/Core>

namespace robot_solver_interface::moveit::detail
{
struct BoundedStep
{
  Eigen::VectorXd delta;
  int iterations = 0;
};

// Solve min ||J*d - desired||^2 + regularization*||d||^2 in a finite, nonempty box.
// Active bounds may be released again; a saturated joint does not freeze other columns.
// Throws on invalid data or non-convergence so the caller rejects the whole input frame.
BoundedStep bounded_least_squares(const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& desired,
                                  const Eigen::VectorXd& lower, const Eigen::VectorXd& upper);
}  // namespace robot_solver_interface::moveit::detail
