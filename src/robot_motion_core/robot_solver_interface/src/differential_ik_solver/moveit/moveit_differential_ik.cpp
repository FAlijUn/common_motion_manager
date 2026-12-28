#include <differential_ik_solver/moveit/moveit_differential_ik.hpp>
#include <robot_kinematics_interface/kinematics.hpp>
#include <differential_ik_solver/moveit/bounded_least_squares.hpp>

#include <Eigen/SVD>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot_solver_interface
{
namespace
{
using robot_kinematics_interface::KinematicsInterface;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Svd = Eigen::JacobiSVD<MatrixXd>;
using Indices = std::vector<Eigen::Index>;

struct Settings
{
  double linear_gain, angular_gain, position_tolerance, orientation_tolerance, seed_tolerance;
  double max_linear_speed, max_angular_speed, max_step, svd_cutoff;
  double min_damping{}, max_damping{}, sigma_threshold{}, continuity_weight{};
  double slow_condition{}, stop_condition{}, leaving_multiplier{};
};

Settings load_settings(const std::string& strategy)
{
  const auto path = std::filesystem::path(ament_index_cpp::get_package_share_directory("robot_solver_interface")) /
                    "config/differential_ik_solver" / (strategy + ".yaml");
  const auto values = YAML::LoadFile(path.string())[strategy];
  auto read = [&](const char* key, bool allow_zero = false) {
    const double value = values[key].as<double>();
    if(!std::isfinite(value) || (allow_zero ? value < 0. : value <= 0.))
    {
      throw std::invalid_argument(path.string() + ": invalid " + key);
    }
    return value;
  };
  Settings settings{read("linear_gain"), read("angular_gain"), read("position_tolerance", true),
                    read("orientation_tolerance", true), read("seed_position_tolerance", true),
                    read("max_linear_speed"), read("max_angular_speed"), read("max_joint_step"),
                    read("singular_value_threshold")};
  if(strategy == "damped_least_squares")
  {
    settings.min_damping = read("min_damping");
    settings.max_damping = read("max_damping");
    settings.sigma_threshold = read("sigma_threshold");
    settings.continuity_weight = read("joint_continuity_weight", true);
    if(settings.max_damping < settings.min_damping)
    {
      throw std::invalid_argument(path.string() + ": reversed damping bounds");
    }
  }
  else
  {
    settings.slow_condition = read("lower_singularity_threshold");
    settings.stop_condition = read("hard_stop_singularity_threshold");
    settings.leaving_multiplier = read("leaving_singularity_threshold_multiplier");
    if(settings.stop_condition <= settings.slow_condition || settings.leaving_multiplier < 1.)
    {
      throw std::invalid_argument(path.string() + ": invalid singularity thresholds");
    }
  }
  return settings;
}

bool valid_pose(const Eigen::Isometry3d& pose)
{
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-5) &&
         std::abs(pose.linear().determinant() - 1.) < 1e-5 &&
         pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-8);
}

bool valid_bounds(const VectorXd& low, const VectorXd& high, Eigen::Index size)
{
  // Allow one-sided and unbounded coordinates (e.g. continuous rotation).
  const double inf = std::numeric_limits<double>::infinity();
  return low.size() == size && high.size() == size && (low.array() <= high.array()).all() &&
         (low.array() < inf).all() && (high.array() > -inf).all();
}

bool valid_request(const KinematicsInterface& kin, const DifferentialIkRequest& r)
{
  const Eigen::Index n = kin.active_joint_names().size();
  const Eigen::Index full = kin.full_joint_names().size();
  const auto& b = r.limits;
  return n > 0 && r.targets.size() == kin.tool_frames().size() && !r.targets.empty() &&
         std::isfinite(r.dt_seconds) && r.dt_seconds > 0. &&
         r.q_seed.size() == full && r.q_seed.allFinite() &&
         (!r.q_measured || (r.q_measured->size() == full && r.q_measured->allFinite())) &&
         (!r.posture_reference || (r.posture_reference->size() == n && r.posture_reference->allFinite())) &&
         r.dq_last_accepted.size() == n && r.dq_last_accepted.allFinite() &&
         valid_bounds(b.q_min, b.q_max, n) && valid_bounds(b.dq_min, b.dq_max, n) &&
         valid_bounds(b.ddq_min, b.ddq_max, n) && b.valid_command_margin() &&
         std::all_of(r.targets.begin(), r.targets.end(), [](const CartesianTarget& target) {
           return target.feedforward_twist.allFinite() && (!target.root_T_tcp || valid_pose(*target.root_T_tcp));
         });
}

Eigen::Vector3d feedback(const Eigen::Vector3d& error, double gain, double tolerance)
{
  const double norm = error.stableNorm();
  if(norm <= tolerance)
  {
    return Eigen::Vector3d::Zero();
  }
  return (gain * (1. - tolerance / norm)) * error;
}

MatrixXd sample(KinematicsInterface& kin, const VectorXd& q, const DifferentialIkRequest& r,
                const Settings& settings, VectorXd* twist = nullptr)
{
  const auto frames = kin.evaluate(q);
  MatrixXd jacobian(6 * frames.size(), kin.active_joint_names().size());
  for(size_t i = 0; i < frames.size(); ++i)
  {
    const auto& frame = frames[i];
    if(frame.jacobian.rows() != 6 || frame.jacobian.cols() != jacobian.cols() ||
       !frame.jacobian.allFinite() || !valid_pose(frame.root_T_tcp))
    {
      throw std::runtime_error("Invalid kinematics result");
    }
    jacobian.middleRows<6>(6 * i) = frame.jacobian;
    if(!twist)
    {
      continue;
    }
    const auto& target = r.targets[i];
    auto velocity = twist->segment<6>(6 * i);
    velocity = target.feedforward_twist;
    if(target.root_T_tcp)
    {
      const auto& desired = *target.root_T_tcp;
      const Eigen::AngleAxisd rotation(desired.linear() * frame.root_T_tcp.linear().transpose());
      velocity.head<3>() += feedback(desired.translation() - frame.root_T_tcp.translation(),
                                     settings.linear_gain, settings.position_tolerance);
      velocity.tail<3>() += feedback(rotation.angle() * rotation.axis(), settings.angular_gain,
                                     settings.orientation_tolerance);
    }
    if(!velocity.allFinite())
    {
      throw std::runtime_error("Non-finite task velocity");
    }
    for(int offset : {0, 3})
    {
      auto part = velocity.segment<3>(offset);
      const double speed = part.stableNorm();
      const double limit = offset == 0 ? settings.max_linear_speed : settings.max_angular_speed;
      if(speed > limit)
      {
        part *= limit / speed;
      }
    }
  }
  return jacobian;
}

double cutoff(const Svd& svd, const Settings& settings)
{
  return settings.svd_cutoff * std::max(1., svd.singularValues()[0]);
}

double condition_number(const Svd& svd, const Settings& settings)
{
  const auto& sigma = svd.singularValues();
  return sigma.minCoeff() <= cutoff(svd, settings) ? std::numeric_limits<double>::infinity() : sigma[0] / sigma.minCoeff();
}

double damping(const Svd& svd, const Settings& settings)
{
  const double ratio = std::min(1., svd.singularValues().minCoeff() / settings.sigma_threshold);
  return settings.min_damping + (settings.max_damping - settings.min_damping) * (1. - ratio * ratio);
}

VectorXd inverse_step(const Svd& svd, const VectorXd& target, double ridge, const Settings& settings)
{
  const auto& s = svd.singularValues();
  VectorXd gains(s.size());
  for(Eigen::Index i = 0; i < s.size(); ++i)
  {
    gains[i] = ridge > 0. ? s[i] / (s[i] * s[i] + ridge) : (s[i] > cutoff(svd, settings) ? 1. / s[i] : 0.);
  }
  return svd.matrixV() * gains.asDiagonal() * (svd.matrixU().transpose() * target);
}

// Look ahead along the weakest singular direction to distinguish entering from leaving a singularity.
double singularity_scale(KinematicsInterface& kin, const VectorXd& q, const Indices& indices,
                         const DifferentialIkRequest& r, const Svd& svd, const VectorXd& twist, const Settings& settings)
{
  const double condition = condition_number(svd, settings);
  if(!std::isfinite(condition))
  {
    return 0.;
  }
  const double slow = settings.slow_condition, stop = settings.stop_condition;
  if(condition <= slow)
  {
    return 1.;
  }
  VectorXd direction = svd.matrixU().rightCols(1);
  VectorXd ahead = q;
  ahead(indices) += 0.01 * inverse_step(svd, direction, 0., settings);
  const Svd next(sample(kin, ahead, r, settings));
  if(condition_number(next, settings) <= condition)
  {
    direction *= -1.;
  }
  const double hard = direction.dot(twist) > 0. ? stop : slow + (stop - slow) * settings.leaving_multiplier;
  return std::clamp((hard - condition) / (hard - slow), 0., 1.);
}

// Intersect the joint-feasible segment with each TCP's linear and angular speed ball.
bool cap_tcp_speeds(VectorXd& dq, const MatrixXd& j, const VectorXd& low, const VectorXd& high, double scale, const Settings& settings)
{
  const VectorXd brake = VectorXd::Zero(dq.size()).cwiseMax(low).cwiseMin(high);
  const VectorXd start = j * brake, end = j * dq;
  if(!start.allFinite() || !end.allFinite())
  {
    return false;
  }
  double first = 0., last = 1.;
  for(Eigen::Index i = 0; i < end.size(); i += 3)
  {
    const auto a = start.segment<3>(i);
    const Eigen::Vector3d diff = end.segment<3>(i) - a;
    const double limit = (i % 6 == 0 ? settings.max_linear_speed : settings.max_angular_speed) * scale;
    if(std::max(a.norm(), end.segment<3>(i).norm()) <= limit)
    {
      continue;
    }
    const double aa = diff.squaredNorm(), ab = a.dot(diff), cc = a.squaredNorm() - limit * limit;
    const double discriminant = ab * ab - aa * cc;
    if(aa == 0. || discriminant < 0. || !std::isfinite(discriminant))
    {
      return false;
    }
    const double root = std::sqrt(discriminant);
    first = std::max(first, (-ab - root) / aa);
    last = std::min(last, (-ab + root) / aa);
    if(first > last)
    {
      return false;
    }
  }
  dq = brake + last * (dq - brake);
  return true;
}

class JacobianSolver final : public DifferentialIkSolver
{
public:
  explicit JacobianSolver(const std::string& strategy)
    : damped_(strategy == "damped_least_squares"), settings_(load_settings(strategy)) {}

  DifferentialIkResult step(KinematicsInterface& kin, const DifferentialIkRequest& r) override
  {
    if(!valid_request(kin, r))
    {
      return {StepStatus::invalid_input, {}, {}};
    }
    try {
      return solve(kin, r);
    } catch (const std::exception&) {
      return {StepStatus::numerical_failure, {}, {}};
    }
  }

private:
  DifferentialIkResult solve(KinematicsInterface& kin, const DifferentialIkRequest& r) const
  {
    const auto& settings = settings_;
    const auto& b = r.limits;
    const double dt = r.dt_seconds;
    const auto& indices = kin.active_indices();
    const VectorXd seed = r.q_seed(indices);
    const VectorXd measured = r.q_measured ? VectorXd((*r.q_measured)(indices)) : seed;
    if((measured.array() < b.q_min.array() - settings.seed_tolerance).any() ||
       (measured.array() > b.q_max.array() + settings.seed_tolerance).any() ||
       (seed.array() < b.q_min.array() - settings.seed_tolerance).any() ||
       (seed.array() > b.q_max.array() + settings.seed_tolerance).any())
    {
      return {StepStatus::infeasible, {}, {}};
    }
    VectorXd lower_position = b.q_min, upper_position = b.q_max;
    b.constrain_command(seed, lower_position, upper_position);
    VectorXd low = b.dq_min.cwiseMax((lower_position - seed) / dt).cwiseMax(r.dq_last_accepted + dt * b.ddq_min);
    VectorXd high = b.dq_max.cwiseMin((upper_position - seed) / dt).cwiseMin(r.dq_last_accepted + dt * b.ddq_max);
    low = low.cwiseMax(-settings.max_step / dt);
    high = high.cwiseMin(settings.max_step / dt);
    if((low.array() > high.array()).any())
    {
      return {StepStatus::infeasible, {}, {}};
    }

    VectorXd twist(6 * r.targets.size());
    MatrixXd jacobian = sample(kin, r.q_seed, r, settings, &twist);
    const Svd svd(jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double lambda = damped_ ? damping(svd, settings) : 0.;
    double scale = damped_ ? 1. : singularity_scale(kin, r.q_seed, indices, r, svd, twist, settings);
    if(r.q_measured && *r.q_measured != r.q_seed)
    {
      const Svd actual(sample(kin, *r.q_measured, r, settings), Eigen::ComputeThinU | Eigen::ComputeThinV);
      if(damped_)
      {
        lambda = std::max(lambda, damping(actual, settings));
      }
      else
      {
        const double measured_scale = singularity_scale(kin, *r.q_measured, indices, r, actual, twist, settings);
        if(measured_scale == 0. && (measured - seed).cwiseAbs().maxCoeff() > 1e-9)
        {
          return {StepStatus::infeasible, {}, {}};
        }
        scale = std::min(scale, measured_scale);
      }
    }
    if(scale == 0. && ((low.array() > 0.).any() || (high.array() < 0.).any()))
    {
      return {StepStatus::infeasible, {}, {}};
    }
    const double continuity = damped_ ? settings.continuity_weight : 0.;
    const double ridge = lambda * lambda + continuity;
    VectorXd prior = VectorXd::Zero(seed.size());
    if(ridge > 0.)
    {
      prior = (continuity / ridge) * r.dq_last_accepted;
    }
    twist *= scale;
    VectorXd dq = prior + inverse_step(svd, twist - jacobian * prior, ridge, settings);
    if(!dq.allFinite())
    {
      return {StepStatus::numerical_failure, {}, {}};
    }
    if((dq.array() < low.array()).any() || (dq.array() > high.array()).any())
    {
      MatrixXd objective = jacobian;
      VectorXd rhs = twist;
      if(ridge > 0.)
      {
        const auto rows = objective.rows(), n = objective.cols();
        objective.conservativeResize(rows + n, n);
        objective.bottomRows(n) = std::sqrt(ridge) * MatrixXd::Identity(n, n);
        rhs.conservativeResize(rows + n);
        rhs.tail(n) = std::sqrt(ridge) * prior;
      }
      dq = moveit::detail::bounded_least_squares(objective, rhs, low, high).delta;
    }
    if(r.posture_reference && scale > 0.)
    {
      // Add secondary posture motion only in directions that preserve both TCP twists.
      const auto rank = (svd.singularValues().array() > cutoff(svd, settings)).count();
      const auto basis = svd.matrixV().leftCols(rank);
      const VectorXd preference = *r.posture_reference - (seed + dt * dq);
      const VectorXd secondary = preference - basis * (basis.transpose() * preference);
      double fraction = 1.;
      for(Eigen::Index i = 0; i < dq.size(); ++i)
      {
        if(secondary[i] > 1e-12)
        {
          fraction = std::min(fraction, (high[i] - dq[i]) / secondary[i]);
        }
        if(secondary[i] < -1e-12)
        {
          fraction = std::min(fraction, (low[i] - dq[i]) / secondary[i]);
        }
      }
      dq += std::clamp(fraction, 0., 1.) * secondary;
    }
    if(!cap_tcp_speeds(dq, jacobian, low, high, scale, settings))
    {
      return {StepStatus::infeasible, {}, {}};
    }
    if(r.filter_velocity)
    {
      r.filter_velocity(dq);
      if(dq.size() != seed.size() || !dq.allFinite())
      {
        return {StepStatus::invalid_input, {}, {}};
      }
      dq = dq.cwiseMax(low).cwiseMin(high);
      if(!cap_tcp_speeds(dq, jacobian, low, high, scale, settings))
      {
        return {StepStatus::infeasible, {}, {}};
      }
    }
    VectorXd q = seed + dt * dq;
    if(!q.allFinite() || !dq.allFinite())
    {
      return {StepStatus::numerical_failure, {}, {}};
    }
    return {StepStatus::success, std::move(q), std::move(dq)};
  }
  bool damped_;
  Settings settings_;
};
}  // namespace

std::unique_ptr<DifferentialIkSolver> moveit::make_differential_ik_solver(std::string_view strategy)
{
  if(strategy == "jacobian_pseudoinverse" || strategy == "damped_least_squares")
  {
    return std::make_unique<JacobianSolver>(std::string(strategy));
  }
  throw std::invalid_argument("Unknown differential IK strategy: " + std::string(strategy));
}
}  // namespace robot_solver_interface
