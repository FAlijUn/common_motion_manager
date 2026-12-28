#include <differential_ik_solver/moveit/bounded_least_squares.hpp>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace robot_solver_interface::moveit::detail
{
BoundedStep bounded_least_squares(const Eigen::MatrixXd& jacobian, const Eigen::VectorXd& desired,
                                  const Eigen::VectorXd& lower, const Eigen::VectorXd& upper)
{
  const auto n = jacobian.cols();
  if(n == 0 || jacobian.rows() != desired.size() || lower.size() != n || upper.size() != n || !jacobian.allFinite() ||
     !desired.allFinite() || !lower.allFinite() || !upper.allFinite() || (lower.array() > upper.array()).any())
  {
    throw std::invalid_argument("Invalid bounded IK problem; empty or invalid bounds");
  }
  // Small ridge makes reduced systems positive definite even with redundant/zero columns.
  const double regularization = 1e-8 * std::max(1.0, jacobian.squaredNorm());
  Eigen::MatrixXd hessian = jacobian.transpose() * jacobian;
  hessian.diagonal().array() += regularization;
  const Eigen::VectorXd rhs = jacobian.transpose() * desired;
  if(!hessian.allFinite() || !rhs.allFinite())
  {
    throw std::invalid_argument("Non-finite bounded IK normal equations");
  }
  const double tolerance = 1e-10 * std::max(1.0, rhs.lpNorm<Eigen::Infinity>());
  Eigen::VectorXd delta = Eigen::VectorXd::Zero(n).cwiseMax(lower).cwiseMin(upper);
  // 0 = free, -1 = lower, +1 = upper, 2 = fixed (zero-width interval).
  std::vector<int> active(n, 0);
  for(Eigen::Index i = 0; i < n; ++i)
  {
    if(lower[i] == upper[i])
    {
      active[i] = 2;
    }
  }
  const int max_iterations = 64 + 16 * static_cast<int>(n);
  for(int iteration = 0; iteration < max_iterations; ++iteration)
  {
    std::vector<Eigen::Index> free;
    for(Eigen::Index i = 0; i < n; ++i)
    {
      if(active[i] == 0)
      {
        free.push_back(i);
      }
    }
    Eigen::VectorXd candidate = delta;
    if(!free.empty())
    {
      Eigen::MatrixXd reduced(free.size(), free.size());
      Eigen::VectorXd reduced_rhs(free.size());
      for(size_t i = 0; i < free.size(); ++i)
      {
        reduced_rhs[i] = rhs[free[i]];
        for(Eigen::Index j = 0; j < n; ++j)
        {
          if(active[j] != 0)
          {
            reduced_rhs[i] -= hessian(free[i], j) * delta[j];
          }
        }
        for(size_t j = 0; j < free.size(); ++j)
        {
          reduced(i, j) = hessian(free[i], free[j]);
        }
      }
      const Eigen::LDLT<Eigen::MatrixXd> decomposition(reduced);
      const Eigen::VectorXd solution = decomposition.solve(reduced_rhs);
      if(decomposition.info() != Eigen::Success || !solution.allFinite())
      {
        throw std::runtime_error("Bounded IK reduced solve failed");
      }
      for(size_t i = 0; i < free.size(); ++i)
      {
        candidate[free[i]] = solution[i];
      }
    }
    double fraction = 1.0;
    Eigen::Index hit = -1;
    int side = 0;
    for(const auto i : free)
    {
      double step_fraction = 1.0;
      int bound = 0;
      if(candidate[i] < lower[i])
      {
        step_fraction = (lower[i] - delta[i]) / (candidate[i] - delta[i]);
        bound = -1;
      }
      else if(candidate[i] > upper[i])
      {
        step_fraction = (upper[i] - delta[i]) / (candidate[i] - delta[i]);
        bound = 1;
      }
      if(bound != 0 && step_fraction <= fraction)
      {
        fraction = std::clamp(step_fraction, 0.0, 1.0);
        hit = i;
        side = bound;
      }
    }
    delta += fraction * (candidate - delta);
    delta = delta.cwiseMax(lower).cwiseMin(upper);  // Roundoff only; re-solve after each active constraint.
    if(hit >= 0)
    {
      delta[hit] = side < 0 ? lower[hit] : upper[hit];
      active[hit] = side;
      continue;
    }
    const Eigen::VectorXd gradient = hessian * delta - rhs;
    Eigen::Index release = -1;
    double violation = tolerance;
    for(Eigen::Index i = 0; i < n; ++i)
    {
      const double value = active[i] == -1 ? -gradient[i] : (active[i] == 1 ? gradient[i] : 0.0);
      if(value > violation)
      {
        violation = value;
        release = i;
      }
    }
    if(release < 0)
    {
      return { delta, iteration + 1 };
    }
    active[release] = 0;
  }
  throw std::runtime_error("Bounded IK did not converge within iteration budget");
}
}  // namespace robot_solver_interface::moveit::detail
