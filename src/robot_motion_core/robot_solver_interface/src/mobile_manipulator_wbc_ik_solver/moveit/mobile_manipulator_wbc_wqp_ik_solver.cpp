#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_wqp_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.hpp>

#include <stdexcept>
#include <utility>

namespace robot_solver_interface::moveit
{
MobileManipulatorWbcWqpIkSolver::MobileManipulatorWbcWqpIkSolver(std::unique_ptr<QpSolver> solver)
  : solver_(std::move(solver))
{
  if(!solver_)
  {
    throw std::invalid_argument("WQP requires a QP solver");
  }
}

void MobileManipulatorWbcWqpIkSolver::reset()
{
  solver_->reset();
}

MobileManipulatorWbcIkResult MobileManipulatorWbcWqpIkSolver::step(MobileManipulatorWbcModel& model,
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

    const auto n = model.q_active().size();
    const auto eq = (bounds_.lower.array() == bounds_.upper.array()).count();
    const auto ineq = bounds_.matrix.rows() - eq;
    builder_.reset(n, eq, ineq);
    builder_.add_tasks(tasks_);  // WQP combines all priorities in a single objective.
    builder_.add_constraint(bounds_);
    const auto& problem = builder_.problem();

    const std::array dimensions{ n, eq, ineq };
    if(dimensions_ != dimensions)
    {
      solver_->initialize(n, eq, ineq);
      dimensions_ = dimensions;
    }
    else if(request.velocity_last_accepted.size() == 0)
    {
      reset();
    }
    const auto& solution = solver_->solve(problem);
    if(solution.status != StepStatus::success)
    {
      return fail(solution.status);
    }
    auto result = detail::integrate_solution(model, request, bounds_, solution.solution);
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
