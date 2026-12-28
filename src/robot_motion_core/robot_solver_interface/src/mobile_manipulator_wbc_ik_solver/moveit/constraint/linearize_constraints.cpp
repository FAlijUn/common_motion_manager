#include <mobile_manipulator_wbc_ik_solver/moveit/constraint/linearize_constraints.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_solver_interface::moveit
{
namespace
{
constexpr Eigen::Index balance_rows = 5;

// Ground reaction F = P_dot + m*g*ez, torque at the base origin = L_dot + (com - base) x F.
// Require a positive Fz and bound (-torque_y, torque_x) / Fz without dividing by a decision variable.
StepStatus append_balance(const CentroidalDynamics& dynamics, const Eigen::VectorXd& last, double dt,
                          MobileManipulatorWbcVelocityConstraint& output, Eigen::Index offset)
{
  constexpr double gravity = 9.80665;
  const auto& s = dynamics.state();
  const auto& config = dynamics.config();
  const Eigen::Matrix3d R = s.root_T_base.linear().transpose();
  const Eigen::Vector3d c = R * (s.com - s.root_T_base.translation());
  const Eigen::Vector2d minimum = config.support_min.array() + config.margin;
  const Eigen::Vector2d maximum = config.support_max.array() - config.margin;
  // Each row projects [F, L_dot] in root axes onto an inward support half-space.
  Eigen::Matrix<double, balance_rows, 6> projection;
  projection.setZero();
  projection.block<1, 3>(0, 0) = R.row(2);
  for(Eigen::Index i = 0; i < 2; ++i)
  {
    const auto low = 1 + 2 * i;
    projection.block<1, 3>(low, 0) = (c[i] - minimum[i]) * R.row(2) - c.z() * R.row(i);
    projection.block<1, 3>(low, 3) = (i == 0 ? -1. : 1.) * R.row(1 - i);
    projection.row(low + 1) = (maximum[i] - minimum[i]) * projection.row(0) - projection.row(low);
  }
  // Multiply the wrench inequalities by dt / mass to keep coefficients independent of the loop rate.
  auto matrix = output.matrix.middleRows<balance_rows>(offset);
  auto lower = output.lower.segment<balance_rows>(offset);
  matrix.noalias() = (projection / s.mass) * s.matrix;
  Eigen::Vector<double, 6> bias = s.bias / s.mass;
  bias.z() += gravity;
  lower.noalias() = matrix * last;
  lower -= dt * (projection * bias);
  lower[0] += dt * gravity * config.min_normal_force_ratio;
  output.upper.segment<balance_rows>(offset).setConstant(std::numeric_limits<double>::infinity());
  // The joint acceleration box often already guarantees some support edges. Remove only
  // provably redundant rows from the numerical solve, keeping the QP workspace size fixed.
  for(Eigen::Index i = 0; i < balance_rows; ++i)
  {
    double minimum_value = 0., maximum_value = 0.;
    for(Eigen::Index j = 0; j < matrix.cols(); ++j)
    {
      const double coefficient = matrix(i, j);
      if(coefficient != 0.)
      {
        minimum_value += coefficient * (coefficient > 0. ? output.lower[j] : output.upper[j]);
        maximum_value += coefficient * (coefficient > 0. ? output.upper[j] : output.lower[j]);
      }
    }
    if(maximum_value < lower[i])
    {
      return StepStatus::infeasible;
    }
    if(minimum_value >= lower[i])
    {
      matrix.row(i).setZero();
      lower[i] = -1.;
    }
  }
  return StepStatus::success;
}

// Keep enough room after this Euler step to stop, even if subsequent periods vary:
// v * dt + v^2 / (2 * deceleration) <= distance. Never relax a hard interval.
double braking_limit(double distance, double dt, double deceleration, double low, double high)
{
  if(high <= 0. || !std::isfinite(distance) || !std::isfinite(deceleration) || deceleration <= 0. ||
     high * dt + .5 * high * high / deceleration <= distance)
  {
    return high;
  }
  // Rationalized positive root avoids cancellation at the command margin.
  const double speed = 2. * distance / (dt + std::sqrt(dt * dt + 2. * distance / deceleration));
  return std::clamp(speed, low, high);
}

bool valid_bounds(const Eigen::VectorXd& low, const Eigen::VectorXd& high, Eigen::Index size)
{
  constexpr double inf = std::numeric_limits<double>::infinity();
  return low.size() == size && high.size() == size && (low.array() <= high.array()).all() &&
         (low.array() < inf).all() && (high.array() > -inf).all();
}
}  // namespace

StepStatus linearize_constraints(const MobileManipulatorWbcModel& model, const MobileManipulatorWbcIkRequest& request,
                                 MobileManipulatorWbcVelocityConstraint& output)
{
  const auto& q = model.q_active();
  const auto n = q.size();
  const auto& b = request.limits;
  const double dt = request.dt_seconds;
  const auto& last = request.velocity_last_accepted.size() == 0 ? model.velocity() : request.velocity_last_accepted;
  if(n == 0 || !std::isfinite(dt) || dt <= 0. || last.size() != n || !last.allFinite() ||
     !valid_bounds(b.q_min, b.q_max, n) || !valid_bounds(b.dq_min, b.dq_max, n) ||
     !valid_bounds(b.ddq_min, b.ddq_max, n) || !b.valid_command_margin())
  {
    return StepStatus::invalid_input;
  }
  const auto& ref = request.command_reference;
  const auto& measured = model.q_measured();
  if(ref.enabled && (!ref.valid() || dt > ref.max_gap_s))
  {
    return StepStatus::invalid_input;
  }
  if((measured.array() < b.q_min.array()).any() || (measured.array() > b.q_max.array()).any())
  {
    return StepStatus::infeasible;
  }
  Eigen::Index rows = n + (model.has_base() ? 2 : 0);
  const auto* dynamics = model.centroidal_dynamics();
  if(dynamics)
  {
    rows += balance_rows;
  }
  for(const auto& constraint : request.constraints)
  {
    if(&constraint == &output || constraint.matrix.cols() != n || !constraint.matrix.allFinite() ||
       !valid_bounds(constraint.lower, constraint.upper, constraint.matrix.rows()))
    {
      return StepStatus::invalid_input;
    }
    rows += constraint.matrix.rows();
  }

  output.matrix.setIdentity(rows, n);
  output.lower.resize(rows);
  output.upper.resize(rows);
  auto lower = output.lower.head(n);
  auto upper = output.upper.head(n);
  lower = b.q_min;
  upper = b.q_max;
  b.constrain_command(q, lower, upper);
  lower = (lower - q) / dt;
  upper = (upper - q) / dt;

  Eigen::Index offset = n;
  if(model.has_base())
  {
    // Base positions integrate in root axes, but the velocity and acceleration caps are in body axes.
    const auto [x, y, yaw] = model.base_indices();
    const auto rotation = Eigen::Rotation2Dd(q[yaw]).toRotationMatrix();
    output.matrix.block<2, 1>(offset, x) = rotation.col(0);
    output.matrix.block<2, 1>(offset, y) = rotation.col(1);
    for(const auto index : { x, y })
    {
      output.lower[offset] = lower[index];
      output.upper[offset] = upper[index];
      lower[index] = b.dq_min[index];
      upper[index] = b.dq_max[index];
      ++offset;
    }
  }
  lower = lower.cwiseMax(b.dq_min).cwiseMax(last + dt * b.ddq_min);
  upper = upper.cwiseMin(b.dq_max).cwiseMin(last + dt * b.ddq_max);
  if((lower.array() > upper.array()).any())
  {
    return StepStatus::infeasible;
  }
  // Planar translation has coupled world-frame limits. Only scalar joint intervals
  // use this stopping-distance bound. If feedback has already consumed the reserve,
  // the fastest admissible deceleration still respects the original hard bounds.
  const auto [x, y, yaw] = model.base_indices();
  for(Eigen::Index i = 0; i < n; ++i)
  {
    if(i == x || i == y || i == yaw)
    {
      continue;
    }
    const double margin = b.command_margin.size() ? b.command_margin[i] : 0.;
    double minimum = b.q_min[i] + margin;
    double maximum = b.q_max[i] - margin;
    if(ref.enabled)
    {
      if(std::abs(q[i] - measured[i]) > ref.tracking_error_stop)
      {
        return StepStatus::infeasible;
      }
      // If feedback moves outside the lead envelope, permit holding or retreating only.
      minimum = std::max(minimum, measured[i] - ref.max_joint_lead);
      maximum = std::min(maximum, measured[i] + ref.max_joint_lead);
      lower[i] = std::max(lower[i], std::min(0., minimum - q[i]) / dt);
      upper[i] = std::min(upper[i], std::max(0., maximum - q[i]) / dt);
      if(lower[i] > upper[i])
      {
        return StepStatus::infeasible;
      }
    }
    const double to_min = std::max(0., q[i] - minimum);
    const double to_max = std::max(0., maximum - q[i]);
    upper[i] = braking_limit(to_max, dt, -b.ddq_min[i], lower[i], upper[i]);
    lower[i] = -braking_limit(to_min, dt, b.ddq_max[i], -upper[i], -lower[i]);
  }
  if(dynamics)
  {
    const auto status = append_balance(*dynamics, last, dt, output, offset);
    if(status != StepStatus::success)
    {
      return status;
    }
    offset += balance_rows;
  }
  for(const auto& constraint : request.constraints)
  {
    const auto count = constraint.matrix.rows();
    output.matrix.middleRows(offset, count) = constraint.matrix;
    output.lower.segment(offset, count) = constraint.lower;
    output.upper.segment(offset, count) = constraint.upper;
    offset += count;
  }
  return StepStatus::success;
}
}  // namespace robot_solver_interface::moveit
