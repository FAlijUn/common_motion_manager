#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hqp_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace robot_solver_interface::moveit
{
MobileManipulatorWbcHqpIkSolver::MobileManipulatorWbcHqpIkSolver(QpSolverFactory factory) : factory_(std::move(factory))
{
  if(!factory_)
  {
    throw std::invalid_argument("HQP requires a QP solver factory");
  }
}

void MobileManipulatorWbcHqpIkSolver::reset()
{
  for(auto& level : levels_)
  {
    if(level.solver)
    {
      level.solver->reset();
    }
  }
}

void MobileManipulatorWbcHqpIkSolver::prepare_levels()
{
  priorities_.clear();
  for(const auto& task : tasks_)
  {
    priorities_.push_back(task.priority);
  }
  std::sort(priorities_.begin(), priorities_.end());
  priorities_.erase(std::unique(priorities_.begin(), priorities_.end()), priorities_.end());

  levels_.resize(priorities_.size());
  for(std::size_t i = 0; i < levels_.size(); ++i)
  {
    auto& level = levels_[i];
    if(!level.solver)
    {
      level.solver = factory_();
      if(!level.solver)
      {
        throw std::invalid_argument("HQP solver factory returned null");
      }
    }
    else if(level.priority != priorities_[i])
    {
      level.solver->reset();
    }
    level.priority = priorities_[i];
  }
}

StepStatus MobileManipulatorWbcHqpIkSolver::Level::solve(const QpProblem& problem, const Eigen::VectorXd* previous)
{
  const QpProblem* qp = &problem;
  // Leave one decimal digit of headroom for box corrections when checking the original task rows.
  constexpr double scale = 10.;
  if(previous)
  {
    // Preserve hard equalities and all achieved outputs, including redundant rows.
    // Solve for z with x = origin + basis * z / scale, scaling the cost by scale^2.
    const auto& origin = *previous;
    qr.compute(problem.A.transpose());
    const auto n = problem.g.size();
    const auto free = n - qr.rank();
    if(free == 0)
    {
      velocity = origin;
      return StepStatus::success;
    }
    basis.setZero(n, free);
    basis.bottomRows(free).setIdentity();
    basis.applyOnTheLeft(qr.householderQ());
    // Avoid amplifying roundoff on fully locked coordinates during backend preconditioning.
    basis = (basis.array().abs() <= qr.threshold()).select(0., basis);
    product.noalias() = problem.H * basis;
    reduced.H.noalias() = basis.transpose() * product;
    velocity.noalias() = problem.H * origin;
    reduced.g.noalias() = scale * basis.transpose() * (velocity + problem.g);
    reduced.A.resize(0, free);
    reduced.C.noalias() = problem.C * basis;
    // The accepted origin can have a small coupled-row residual. Keep z = 0 feasible
    // and recheck the resulting command against the original bounds at every level.
    reduced.lower.noalias() = problem.C * origin;
    reduced.upper = scale * (problem.upper - reduced.lower).cwiseMax(0.);
    reduced.lower = scale * (problem.lower - reduced.lower).cwiseMin(0.);
    qp = &reduced;
  }

  const std::array shape{ qp->g.size(), qp->A.rows(), qp->C.rows() };
  if(dimensions != shape)
  {
    solver->initialize(shape[0], shape[1], shape[2]);
    dimensions = shape;
  }
  else if(previous)
  {
    // QR can change the basis between cycles. Only the first level has stable coordinates.
    solver->reset();
  }
  const auto& result = solver->solve(*qp);
  if(result.status != StepStatus::success)
  {
    return result.status;
  }
  if(result.solution.size() != shape[0] || !result.solution.allFinite())
  {
    return StepStatus::numerical_failure;
  }
  if(previous)
  {
    velocity = *previous;
    velocity.noalias() += basis * result.solution / scale;
  }
  else
  {
    velocity = result.solution;
  }
  return StepStatus::success;
}

StepStatus MobileManipulatorWbcHqpIkSolver::solve_levels()
{
  const auto n = bounds_.matrix.cols();
  const auto hard_eq = (bounds_.lower.array() == bounds_.upper.array()).count();
  const auto ineq = bounds_.matrix.rows() - hard_eq;
  auto eq = hard_eq;
  for(std::size_t i = 0; i < levels_.size(); ++i)
  {
    auto& level = levels_[i];
    auto& builder = level.builder;
    builder.reset(n, eq, ineq);
    builder.add_constraint(bounds_);
    builder.add_tasks(tasks_, level.priority);
    const auto* previous = i == 0 ? nullptr : &levels_[i - 1];
    if(previous)
    {
      // Copy existing locks unchanged and append only the preceding level's achieved outputs.
      const auto& prior = previous->builder.problem();
      const auto locks = prior.A.rows() - hard_eq;
      builder.add_equality_constraint(prior.A.bottomRows(locks), prior.b.tail(locks));
      for(const auto& task : tasks_)
      {
        if(task.priority == previous->priority)
        {
          builder.add_task_lock(task, previous->velocity);
        }
      }
    }

    const auto& problem = builder.problem();
    const auto status = level.solve(problem, previous ? &previous->velocity : nullptr);
    if(status != StepStatus::success)
    {
      return status;
    }
    if(!detail::checked_velocity(bounds_, level.velocity, level.velocity))
    {
      return StepStatus::numerical_failure;
    }
    // Box correction must not invalidate an earlier task lock.
    for(Eigen::Index row = hard_eq; row < eq; ++row)
    {
      const double residual = problem.A.row(row).dot(level.velocity) - problem.b[row];
      if(!std::isfinite(residual) || std::abs(residual) > detail::constraint_tolerance)
      {
        return StepStatus::numerical_failure;
      }
    }
    for(const auto& task : tasks_)
    {
      if(task.priority == level.priority)
      {
        eq += task.A.rows();
      }
    }
  }
  return StepStatus::success;
}

MobileManipulatorWbcIkResult MobileManipulatorWbcHqpIkSolver::step(MobileManipulatorWbcModel& model,
                                                                   const MobileManipulatorWbcIkRequest& request)
{
  const auto fail = [this](StepStatus status) {
    reset();
    return MobileManipulatorWbcIkResult{ status, {}, {} };
  };
  try
  {
    const auto status = detail::linearize_request(model, request, tasks_, bounds_);
    if(status != StepStatus::success)
    {
      return fail(status);
    }
    if(request.velocity_last_accepted.size() == 0)
    {
      reset();
    }
    prepare_levels();
    const auto solved = solve_levels();
    if(solved != StepStatus::success)
    {
      return fail(solved);
    }
    auto result = detail::integrate_solution(model, request, bounds_, levels_.back().velocity);
    if(result.status != StepStatus::success)
    {
      return fail(result.status);
    }
    return result;
  }
  catch(const std::invalid_argument&)
  {
    return fail(StepStatus::invalid_input);
  }
  catch(const std::exception&)
  {
    return fail(StepStatus::numerical_failure);
  }
}
}  // namespace robot_solver_interface::moveit
