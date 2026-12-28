#pragma once

#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_constraint.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/task/linearize_tasks.hpp>

#include <Eigen/Core>
#include <optional>
#include <span>

namespace robot_solver_interface::moveit
{
// Dense velocity QP in the model's active coordinate order.
// min 0.5 * x^T H x + g^T x, subject to A x = b and lower <= C x <= upper.
struct QpProblem
{
  Eigen::MatrixXd H;
  Eigen::VectorXd g;

  Eigen::MatrixXd A;
  Eigen::VectorXd b;

  Eigen::MatrixXd C;
  Eigen::VectorXd lower, upper;
};

class QpProblemBuilder
{
public:
  // Grow constraint storage as rows are appended.
  void reset(Eigen::Index variables);

  // Exact row counts allow storage reuse across cycles. Count equal bounds as equalities.
  void reset(Eigen::Index variables, Eigen::Index equality_rows, Eigen::Index inequality_rows);

  // Each task contributes 0.5 * weight * ||A x - b||^2, omitting the constant term.
  void add_task(const LinearizedTask& task);
  // No priority selects all tasks for WQP. HQP can select one level at a time.
  void add_tasks(std::span<const LinearizedTask> tasks, std::optional<std::size_t> priority = std::nullopt);

  void add_constraint(const MobileManipulatorWbcVelocityConstraint& constraint);
  void add_equality_constraint(Eigen::Ref<const Eigen::MatrixXd> A, Eigen::Ref<const Eigen::VectorXd> b);
  // Preserve the achieved output A * solution, even when the original target was unreachable.
  void add_task_lock(const LinearizedTask& task, Eigen::Ref<const Eigen::VectorXd> solution);

  // Borrowed until the next modification. All declared constraint rows must have been supplied.
  const QpProblem& problem() const;

private:
  void prepare_rows(Eigen::Index equalities, Eigen::Index inequalities);
  Eigen::Index variables() const;

  QpProblem problem_;
  Eigen::Index equality_rows_{ 0 }, inequality_rows_{ 0 };
  bool fixed_size_{ false };
};
}  // namespace robot_solver_interface::moveit
