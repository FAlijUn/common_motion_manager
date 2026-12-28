#include <differential_ik_solver/curobo/curobo_differential_ik.hpp>
#include <curobo_robot_runtime/differential_ik.h>
#include <robot_kinematics_interface/curobo/kinematics.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace robot_solver_interface::curobo
{
namespace
{
using robot_kinematics_interface::KinematicsInterface;
using Eigen::VectorXd;
using NativeLm = ::curobo::robot::DifferentialIk;

std::vector<float> floats(const VectorXd& values)
{
  return {values.data(), values.data() + values.size()};
}
// In one signed direction, find the fastest reachable next velocity that leaves room
// to brake if feedback stops advancing. The next command integrates at the actual dt.
double braking_velocity(double low, double high, double previous_velocity, double dt,
                        double speed_limit, double room, double deceleration, double jerk)
{
  auto can_brake = [&](double velocity) {
    const double acceleration = (velocity - previous_velocity) / dt;
    const double outward_acceleration = std::max(0., acceleration);
    const double peak_velocity = velocity + outward_acceleration * outward_acceleration / (2. * jerk);
    if(peak_velocity > speed_limit)
    {
      return false;
    }
    if(peak_velocity <= 0.)
    {
      return true;
    }

    // Apply -jerk until velocity reaches zero or acceleration reaches -deceleration.
    const double stop_time = (acceleration + std::sqrt(std::max(0., acceleration * acceleration + 2. * jerk * velocity))) / jerk;
    const double ramp_time = std::min(stop_time, (acceleration + deceleration) / jerk);
    double travel = ramp_time * (velocity + ramp_time * (0.5 * acceleration - jerk * ramp_time / 6.));
    if(ramp_time < stop_time)
    {
      if(deceleration <= 0.)
      {
        return false;
      }
      const double ramp_velocity = velocity + ramp_time * (acceleration - 0.5 * jerk * ramp_time);
      travel += ramp_velocity * ramp_velocity / (2. * deceleration);
    }
    return dt * velocity + std::max(0., travel) <= room;
  };

  if(can_brake(high))
  {
    return high;
  }
  // A disturbance can move the feedback envelope inward. Use maximum legal
  // braking in that direction; low and high already satisfy every hard limit this tick.
  if(!can_brake(low))
  {
    return low;
  }
  for(int i = 0; i < 32; ++i)
  {
    const double mid = std::midpoint(low, high);
    if(can_brake(mid))
    {
      low = mid;
    }
    else
    {
      high = mid;
    }
  }
  return low;
}
}  // namespace

DifferentialIkResult CuRoboDifferentialIk::servo_step(const DifferentialIkRequest& request, const VectorXd& target_q,
                                        const VectorXd& actual, const VectorXd& command_start) const
{
  const auto& limits = request.limits;
  const double dt = request.dt_seconds;
  // Position-target servo: feedback from the robot, integration from the last accepted command.
  const VectorXd last_acceleration = request.ddq_last_accepted.size() ? request.ddq_last_accepted : VectorXd::Zero(actual.size());
  const VectorXd min_acceleration = limits.ddq_min.cwiseMax((last_acceleration.array() - max_jerk_ * dt).matrix());
  const VectorXd max_acceleration = limits.ddq_max.cwiseMin((last_acceleration.array() + max_jerk_ * dt).matrix());
  // If feedback has already fallen outside the lead envelope, permit only motion
  // toward it. Physical position limits still apply in both directions.
  VectorXd q_min = limits.q_min.cwiseMax(command_start.cwiseMin((actual.array() - request.max_command_lead).matrix()));
  VectorXd q_max = limits.q_max.cwiseMin(command_start.cwiseMax((actual.array() + request.max_command_lead).matrix()));
  limits.constrain_command(command_start, q_min, q_max);
  VectorXd low = limits.dq_min.cwiseMax((q_min - command_start) / dt)
                     .cwiseMax(request.dq_last_accepted + dt * min_acceleration);
  VectorXd high = limits.dq_max.cwiseMin((q_max - command_start) / dt)
                      .cwiseMin(request.dq_last_accepted + dt * max_acceleration);
  if((low.array() > high.array()).any())
  {
    return {StepStatus::infeasible, {}, {}};
  }
  for(Eigen::Index i = 0; i < actual.size(); ++i)
  {
    const double upper = braking_velocity(low[i], high[i], request.dq_last_accepted[i], dt,
                                          limits.dq_max[i], q_max[i] - command_start[i], -limits.ddq_min[i], max_jerk_);
    low[i] = -braking_velocity(-high[i], -low[i], -request.dq_last_accepted[i], dt,
                               -limits.dq_min[i], command_start[i] - q_min[i], limits.ddq_max[i], max_jerk_);
    high[i] = upper;
  }
  if((low.array() > high.array()).any())
  {
    return {StepStatus::infeasible, {}, {}};
  }
  const VectorXd error = target_q - actual;
  const VectorXd target_velocity = error / ik_dt_;
  VectorXd velocity = target_velocity + position_gain_ * error - velocity_damping_ * request.dq_measured;
  velocity = velocity.cwiseMax(low).cwiseMin(high);
  if(request.filter_velocity)
  {
    request.filter_velocity(velocity);
  }
  velocity = velocity.cwiseMax(low).cwiseMin(high);
  VectorXd command = command_start + dt * velocity;
  if(!command.allFinite())
  {
    return {StepStatus::numerical_failure, {}, {}};
  }
  return {StepStatus::success, std::move(command), std::move(velocity)};
}

CuRoboDifferentialIk::CuRoboDifferentialIk(const KinematicsInterface& model) : model_(model)
{
  const auto file = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                    "/config/differential_ik_solver/curobo_lm.yaml";
  ::curobo::robot::DifferentialIkConfig lm;
  try {
    const auto cfg = YAML::LoadFile(file)["curobo_lm"];
    lm.iterations = cfg["iterations"].as<int>();
    lm.optimization_dt = cfg["optimization_dt"].as<float>();
    lm.position_weight = cfg["position_weight"].as<float>();
    lm.orientation_weight = cfg["orientation_weight"].as<float>();
    lm.velocity_weight = cfg["velocity_weight"].as<float>();
    lm.acceleration_weight = cfg["acceleration_weight"].as<float>();
    const auto servo = cfg["servo"];
    position_gain_ = servo["position_gain"].as<double>();
    velocity_damping_ = servo["velocity_damping"].as<double>();
    max_jerk_ = servo["max_jerk_rad_s3"].as<double>();
    if(!std::isfinite(position_gain_) || position_gain_ < 0. || !std::isfinite(velocity_damping_) ||
       velocity_damping_ < 0. || !std::isfinite(max_jerk_) || max_jerk_ <= 0.)
    {
      throw std::invalid_argument("Invalid joint servo gains or jerk limit");
    }
  } catch (const std::exception& e) {
    throw std::invalid_argument(file + ": " + e.what());
  }
  ik_dt_ = lm.optimization_dt;
  lm_ = robot_kinematics_interface::make_curobo_differential_ik(model, lm);
}

CuRoboDifferentialIk::~CuRoboDifferentialIk() = default;

DifferentialIkResult CuRoboDifferentialIk::step(KinematicsInterface& kin, const DifferentialIkRequest& request)
{
  const auto& measured_velocity = request.dq_measured;
  const auto& limits = request.limits;
  const auto& indices = kin.active_indices();
  const double dt = request.dt_seconds;
  const Eigen::Index n = indices.size();
  const Eigen::Index full = kin.full_joint_names().size();
  auto valid = [](const VectorXd& values, Eigen::Index count) {
    return values.size() == count && values.allFinite();
  };
  if(&kin != &model_ || !request.q_measured || !valid(*request.q_measured, full) || !valid(request.q_seed, full) ||
     request.targets.size() != kin.tool_frames().size() || !valid(measured_velocity, n) ||
     (request.ddq_last_accepted.size() && !valid(request.ddq_last_accepted, n)) ||
     !valid(request.dq_last_accepted, n) || !(request.max_command_lead >= 0.) || !std::isfinite(dt) || dt <= 0.)
  {
    return {StepStatus::invalid_input, {}, {}};
  }
  for(const auto* bounds : {&limits.q_min, &limits.q_max, &limits.dq_min, &limits.dq_max,
                             &limits.ddq_min, &limits.ddq_max})
  {
    if(!valid(*bounds, n))
    {
      return {StepStatus::invalid_input, {}, {}};
    }
  }

  if(!limits.valid_command_margin())
  {
    return {StepStatus::invalid_input, {}, {}};
  }
  const VectorXd actual = (*request.q_measured)(indices), command_start = request.q_seed(indices);
  if((actual.array() < limits.q_min.array() - 1e-6).any() || (actual.array() > limits.q_max.array() + 1e-6).any())
  {
    return {StepStatus::infeasible, {}, {}};
  }
  VectorXd lower = limits.q_min.cwiseMax(actual + ik_dt_ * limits.dq_min);
  VectorXd upper = limits.q_max.cwiseMin(actual + ik_dt_ * limits.dq_max);
  limits.constrain_command(actual, lower, upper);
  if((lower.array() > upper.array()).any())
  {
    return {StepStatus::infeasible, {}, {}};
  }
  std::vector<NativeLm::Goal> goals(request.targets.size());
  for(size_t i = 0; i < goals.size(); ++i)
  {
    const auto& target = request.targets[i];
    if(!target.root_T_tcp)
    {
      continue;
    }
    // Express the feedforward displacement and rotation in model-root axes.
    const Eigen::Vector3d p = target.root_T_tcp->translation() + ik_dt_ * target.feedforward_twist.head<3>();
    const Eigen::Vector3d rotation_step = ik_dt_ * target.feedforward_twist.tail<3>();
    Eigen::Quaterniond rotation(target.root_T_tcp->linear());
    if(rotation_step.norm() > 0.)
    {
      rotation = Eigen::AngleAxisd(rotation_step.norm(), rotation_step.normalized()) * rotation;
    }
    goals[i] = {{float(p.x()), float(p.y()), float(p.z())},
                 {float(rotation.w()), float(rotation.x()), float(rotation.y()), float(rotation.z())}, 1};
  }
  const auto local = lm_->solve(floats(*request.q_measured), floats(measured_velocity), floats(lower), floats(upper), goals);
  const VectorXd target_q = Eigen::Map<const Eigen::VectorXf>(local.data(), n).cast<double>();

  return servo_step(request, target_q, actual, command_start);
}
}  // namespace robot_solver_interface::curobo
