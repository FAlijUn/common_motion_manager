#include <mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_wqp_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hqp_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hybrid_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/constraint/linearize_constraints.hpp>

#include <cmath>
#include <stdexcept>
#include <string>

namespace robot_solver_interface::moveit
{
std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view strategy)
{
  if(strategy == "wqp")
  {
    return std::make_unique<MobileManipulatorWbcWqpIkSolver>();
  }
  if(strategy == "hqp")
  {
    return std::make_unique<MobileManipulatorWbcHqpIkSolver>();
  }
  if(strategy == "hybrid")
  {
    return std::make_unique<MobileManipulatorWbcHybridIkSolver>();
  }
  throw std::invalid_argument("Unknown MoveIt WBC strategy '" + std::string(strategy) +
                              "'. Expected wqp, hqp or hybrid");
}

namespace detail
{
StepStatus linearize_request(MobileManipulatorWbcModel& model, const MobileManipulatorWbcIkRequest& request,
                             std::vector<LinearizedTask>& tasks, MobileManipulatorWbcVelocityConstraint& bounds)
{
  if(request.tasks.empty() || !std::isfinite(request.dt_seconds) || request.dt_seconds <= 0.)
  {
    return StepStatus::invalid_input;
  }
  tasks.resize(request.tasks.size());
  const auto& last_q = request.position_last_accepted;
  std::span<const double> reference;
  if(request.command_reference.enabled)
  {
    reference = { last_q.data(), static_cast<std::size_t>(last_q.size()) };
  }
  linearize_tasks(model, request.state, request.tasks, tasks, reference);
  const auto status = linearize_constraints(model, request, bounds);
  if(status != StepStatus::success)
  {
    return status;
  }
  // Combine w ||v||² + s ||v - last||² into the existing identity rows at the same priority.
  const auto& last = request.velocity_last_accepted.size() ? request.velocity_last_accepted : model.velocity();
  for(std::size_t i = 0; i < tasks.size(); ++i)
  {
    if(const auto* reg = std::get_if<RegularizationTask>(&request.tasks[i].target))
    {
      const double smoothing = reg->smoothing_weight;
      if(!std::isfinite(smoothing) || smoothing < 0.)
      {
        return StepStatus::invalid_input;
      }
      if(smoothing > 0.)
      {
        tasks[i].weight += smoothing;
        tasks[i].b = (smoothing / tasks[i].weight) * last;
      }
    }
  }
  const auto& q = model.q_active();
  if((q.array() < request.limits.q_min.array()).any() || (q.array() > request.limits.q_max.array()).any())
  {
    return StepStatus::infeasible;
  }
  return StepStatus::success;
}

bool checked_velocity(const MobileManipulatorWbcVelocityConstraint& bounds, const Eigen::VectorXd& velocity,
                      Eigen::VectorXd& command)
{
  const auto n = bounds.matrix.cols();
  if(velocity.size() != n || !velocity.allFinite())
  {
    return false;
  }

  // The first n rows are independent velocity intervals. Remove small solver residuals
  // here so they cannot accumulate across cycles at a limit or inside a command margin.
  constexpr double tolerance = constraint_tolerance;
  const auto lower = bounds.lower.head(n);
  const auto upper = bounds.upper.head(n);
  if((velocity.array() < lower.array() - tolerance).any() || (velocity.array() > upper.array() + tolerance).any())
  {
    return false;
  }
  command = velocity.cwiseMax(lower).cwiseMin(upper);
  // Recheck coupled rows after the correction, including world-frame base bounds and user equalities.
  for(Eigen::Index row = n; row < bounds.matrix.rows(); ++row)
  {
    const double value = bounds.matrix.row(row).dot(command);
    if(!std::isfinite(value) || value < bounds.lower[row] - tolerance || value > bounds.upper[row] + tolerance)
    {
      return false;
    }
  }
  return true;
}

MobileManipulatorWbcIkResult integrate_solution(const MobileManipulatorWbcModel& model,
                                                const MobileManipulatorWbcIkRequest& request,
                                                const MobileManipulatorWbcVelocityConstraint& bounds,
                                                const Eigen::VectorXd& velocity)
{
  MobileManipulatorWbcIkResult result;
  if(!checked_velocity(bounds, velocity, result.velocity_cmd))
  {
    return { StepStatus::numerical_failure, {}, {} };
  }
  const auto& q = model.q_active();
  result.q_cmd = result.velocity_cmd;
  model.to_joint_rates(result.q_cmd);
  result.q_cmd = q + request.dt_seconds * result.q_cmd;
  if(!result.q_cmd.allFinite() || (result.q_cmd.array() < request.limits.q_min.array()).any() ||
     (result.q_cmd.array() > request.limits.q_max.array()).any())
  {
    return { StepStatus::numerical_failure, {}, {} };
  }
  result.status = StepStatus::success;
  return result;
}
}  // namespace detail
}  // namespace robot_solver_interface::moveit
