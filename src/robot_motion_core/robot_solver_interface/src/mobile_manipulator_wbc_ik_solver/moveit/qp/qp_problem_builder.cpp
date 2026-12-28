#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_problem_builder.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_solver_interface::moveit
{
namespace
{
void validate_task(const LinearizedTask& task, Eigen::Index variables)
{
  if(task.A.cols() != variables || task.A.rows() == 0 || task.A.rows() != task.b.size() || !task.A.allFinite() ||
     !task.b.allFinite() || !std::isfinite(task.weight) || task.weight <= 0.)
  {
    throw std::invalid_argument("Invalid WBC task dimensions, coefficients or weight");
  }
}
}  // namespace

void QpProblemBuilder::reset(Eigen::Index variables)
{
  reset(variables, 0, 0);
  fixed_size_ = false;
}

void QpProblemBuilder::reset(Eigen::Index variables, Eigen::Index equality_rows, Eigen::Index inequality_rows)
{
  if(variables <= 0 || equality_rows < 0 || inequality_rows < 0)
  {
    throw std::invalid_argument("Invalid QP dimensions");
  }
  problem_.H.setZero(variables, variables);
  problem_.g.setZero(variables);
  problem_.A.resize(equality_rows, variables);
  problem_.b.resize(equality_rows);
  problem_.C.resize(inequality_rows, variables);
  problem_.lower.resize(inequality_rows);
  problem_.upper.resize(inequality_rows);
  equality_rows_ = inequality_rows_ = 0;
  fixed_size_ = true;
}

Eigen::Index QpProblemBuilder::variables() const
{
  if(problem_.g.size() == 0)
  {
    throw std::logic_error("Reset the QP builder before use");
  }
  return problem_.g.size();
}

void QpProblemBuilder::add_task(const LinearizedTask& task)
{
  validate_task(task, variables());
  problem_.H.noalias() += task.weight * (task.A.transpose() * task.A);
  problem_.g.noalias() -= task.weight * (task.A.transpose() * task.b);
}

void QpProblemBuilder::add_tasks(std::span<const LinearizedTask> tasks, std::optional<std::size_t> priority)
{
  for(const auto& task : tasks)
  {
    if(!priority || task.priority == *priority)
    {
      add_task(task);
    }
  }
}

void QpProblemBuilder::prepare_rows(Eigen::Index equalities, Eigen::Index inequalities)
{
  if(fixed_size_)
  {
    if(equalities > problem_.A.rows() - equality_rows_ || inequalities > problem_.C.rows() - inequality_rows_)
    {
      throw std::length_error("Exceeded the declared QP constraint row counts");
    }
    return;
  }
  if(equalities > 0)
  {
    problem_.A.conservativeResize(equality_rows_ + equalities, Eigen::NoChange);
    problem_.b.conservativeResize(equality_rows_ + equalities);
  }
  if(inequalities > 0)
  {
    problem_.C.conservativeResize(inequality_rows_ + inequalities, Eigen::NoChange);
    problem_.lower.conservativeResize(inequality_rows_ + inequalities);
    problem_.upper.conservativeResize(inequality_rows_ + inequalities);
  }
}

void QpProblemBuilder::add_constraint(const MobileManipulatorWbcVelocityConstraint& constraint)
{
  const auto& [matrix, lower, upper] = constraint;
  constexpr double inf = std::numeric_limits<double>::infinity();
  if(matrix.cols() != variables() || matrix.rows() != lower.size() || matrix.rows() != upper.size() ||
     !matrix.allFinite() || !(lower.array() <= upper.array()).all() || (lower.array() == inf).any() ||
     (upper.array() == -inf).any())
  {
    throw std::invalid_argument("Invalid QP velocity constraint dimensions, coefficients or bounds");
  }
  const auto equalities = (lower.array() == upper.array()).count();
  prepare_rows(equalities, matrix.rows() - equalities);
  if(equalities == 0)
  {
    // Usual WBC case. Copy the whole column-major block instead of strided rows.
    problem_.C.middleRows(inequality_rows_, matrix.rows()) = matrix;
    problem_.lower.segment(inequality_rows_, matrix.rows()) = lower;
    problem_.upper.segment(inequality_rows_, matrix.rows()) = upper;
    inequality_rows_ += matrix.rows();
    return;
  }
  for(Eigen::Index i = 0; i < matrix.rows(); ++i)
  {
    if(lower[i] == upper[i])
    {
      problem_.A.row(equality_rows_) = matrix.row(i);
      problem_.b[equality_rows_++] = lower[i];
    }
    else
    {
      problem_.C.row(inequality_rows_) = matrix.row(i);
      problem_.lower[inequality_rows_] = lower[i];
      problem_.upper[inequality_rows_++] = upper[i];
    }
  }
}

void QpProblemBuilder::add_equality_constraint(Eigen::Ref<const Eigen::MatrixXd> A, Eigen::Ref<const Eigen::VectorXd> b)
{
  if(A.cols() != variables() || A.rows() != b.size() || !A.allFinite() || !b.allFinite())
  {
    throw std::invalid_argument("Invalid QP equality dimensions or coefficients");
  }
  prepare_rows(A.rows(), 0);
  problem_.A.middleRows(equality_rows_, A.rows()) = A;
  problem_.b.segment(equality_rows_, A.rows()) = b;
  equality_rows_ += A.rows();
}

void QpProblemBuilder::add_task_lock(const LinearizedTask& task, Eigen::Ref<const Eigen::VectorXd> solution)
{
  validate_task(task, variables());
  if(solution.size() != task.A.cols() || !solution.allFinite())
  {
    throw std::invalid_argument("Invalid higher-priority QP solution");
  }
  const auto rows = task.A.rows();
  prepare_rows(rows, 0);
  problem_.A.middleRows(equality_rows_, rows) = task.A;
  problem_.b.segment(equality_rows_, rows).noalias() = task.A * solution;
  equality_rows_ += rows;
}

const QpProblem& QpProblemBuilder::problem() const
{
  variables();
  if(equality_rows_ != problem_.A.rows() || inequality_rows_ != problem_.C.rows())
  {
    throw std::logic_error("Incomplete QP constraint rows");
  }
  if(!problem_.H.allFinite() || !problem_.g.allFinite() || !problem_.b.allFinite())
  {
    throw std::overflow_error("Non-finite QP objective or task lock");
  }
  return problem_;
}
}  // namespace robot_solver_interface::moveit
