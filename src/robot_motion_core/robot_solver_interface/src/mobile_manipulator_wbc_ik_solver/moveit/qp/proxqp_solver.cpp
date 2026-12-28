#include <mobile_manipulator_wbc_ik_solver/moveit/qp/proxqp_solver.hpp>

#include <proxsuite/proxqp/dense/dense.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_solver_interface::moveit
{
namespace proxqp = proxsuite::proxqp;

struct ProxQpSolver::Workspace
{
  Workspace(Eigen::Index n, Eigen::Index eq, Eigen::Index ineq) : qp(n, eq, ineq), H(n, n), A(eq, n), C(ineq, n)
  {
  }

  bool accepts(const QpProblem& p) const
  {
    constexpr double inf = std::numeric_limits<double>::infinity();
    const auto n = H.rows();
    return p.H.rows() == n && p.H.cols() == n && p.g.size() == n && p.A.rows() == A.rows() && p.A.cols() == n &&
           p.b.size() == A.rows() && p.C.rows() == C.rows() && p.C.cols() == n && p.lower.size() == C.rows() &&
           p.upper.size() == C.rows() && p.H.allFinite() && p.H.isApprox(p.H.transpose()) && p.g.allFinite() &&
           p.A.allFinite() && p.b.allFinite() && p.C.allFinite() && (p.lower.array() <= p.upper.array()).all() &&
           (p.lower.array() < inf).all() && (p.upper.array() > -inf).all();
  }

  proxqp::dense::QP<double> qp;
  // ProxQP expects row-major matrices. Reuse these conversions on every update.
  proxqp::dense::Mat<double> H, A, C;
};

ProxQpSolver::ProxQpSolver(Settings settings) : settings_(settings)
{
  if(!std::isfinite(settings.eps_abs) || settings.eps_abs <= 0. || !std::isfinite(settings.eps_rel) ||
     settings.eps_rel < 0. || settings.max_iter <= 0)
  {
    throw std::invalid_argument("ProxQP requires finite eps_abs > 0, eps_rel >= 0 and max_iter > 0");
  }
}

ProxQpSolver::~ProxQpSolver() = default;

void ProxQpSolver::initialize(Eigen::Index variables, Eigen::Index equalities, Eigen::Index inequalities)
{
  if(variables <= 0 || equalities < 0 || inequalities < 0)
  {
    throw std::invalid_argument("Invalid ProxQP dimensions");
  }
  workspace_ = std::make_unique<Workspace>(variables, equalities, inequalities);
  auto& options = workspace_->qp.settings;
  options.eps_abs = settings_.eps_abs;
  options.eps_rel = settings_.eps_rel;
  options.max_iter = settings_.max_iter;
  options.verbose = settings_.verbose;
  result_ = {};
  result_.solution.resize(variables);
}

void ProxQpSolver::reset()
{
  if(workspace_)
  {
    workspace_->qp.cleanup();
  }
  result_ = {};
}

const QpResult& ProxQpSolver::solve(const QpProblem& problem)
{
  if(!workspace_ || !workspace_->accepts(problem))
  {
    reset();
    return result_;
  }

  auto& w = *workspace_;
  auto& qp = w.qp;
  // A known feasible point rules out a primal infeasibility certificate. ProxQP tests
  // the certificate's support against -eps_primal_inf * ||dual direction||.
  // A zero threshold still accepts a zero support on opposite active bounds.
  const bool zero_feasible =
      problem.b.isZero(0.) && (problem.lower.array() <= 0.).all() && (problem.upper.array() >= 0.).all();
  const bool previous_solution = result_.status == StepStatus::success;
  // Acceleration bounds can exclude zero. Check the warm start against the *current*
  // coupled rows too, since the centroidal map changes each cycle. No feasibility tolerance here.
  bool previous_feasible = previous_solution && settings_.warm_start && problem.A.rows() == 0;
  if(!zero_feasible && previous_feasible)
  {
    // WBC clips the raw iterate to its independent velocity intervals before integrating.
    // Project a copy into today's box as a candidate witness, leaving ProxQP's own iterate intact.
    const auto n = problem.g.size();
    if(problem.C.rows() >= n && problem.C.topRows(n).isIdentity(0.))
    {
      result_.solution = result_.solution.cwiseMax(problem.lower.head(n)).cwiseMin(problem.upper.head(n));
    }
    for(Eigen::Index i = 0; i < problem.C.rows(); ++i)
    {
      const double value = problem.C.row(i).dot(result_.solution);
      if(!std::isfinite(value) || value < problem.lower[i] || value > problem.upper[i])
      {
        previous_feasible = false;
        break;
      }
    }
  }
  static const proxqp::Settings<double> defaults;
  qp.settings.eps_primal_inf =
      zero_feasible || previous_feasible ? std::numeric_limits<double>::infinity() : defaults.eps_primal_inf;
  // At an HQP origin many projected inequalities are active. Resetting the penalty
  // to a loose value on stagnation can repeatedly undo progress on these narrow
  // intervals. Keep the strongest penalty on restart only when zero proves feasibility.
  qp.settings.cold_reset_mu_in = zero_feasible ? qp.settings.mu_min_in : defaults.cold_reset_mu_in;
  qp.settings.cold_reset_mu_in_inv = zero_feasible ? qp.settings.mu_max_in_inv : defaults.cold_reset_mu_in_inv;
  result_.warm_started = previous_solution && settings_.warm_start;
  qp.settings.initial_guess = result_.warm_started ? proxqp::InitialGuessStatus::WARM_START_WITH_PREVIOUS_RESULT :
                                                     proxqp::InitialGuessStatus::NO_INITIAL_GUESS;
  w.H = problem.H;
  w.A = problem.A;
  w.C = problem.C;
  try
  {
    if(previous_solution)
    {
      qp.update(w.H, problem.g, w.A, problem.b, w.C, problem.lower, problem.upper);
    }
    else
    {
      qp.init(w.H, problem.g, w.A, problem.b, w.C, problem.lower, problem.upper);
    }
    qp.solve();
  }
  catch(const std::invalid_argument&)
  {
    reset();
    return result_;
  }
  catch(const std::runtime_error&)
  {
    reset();
    result_.status = StepStatus::numerical_failure;
    return result_;
  }

  const auto& info = qp.results.info;
  result_.iterations = info.iter;
  result_.primal_residual = info.pri_res;
  result_.dual_residual = info.dua_res;
  using Status = proxqp::QPSolverOutput;
  if(info.status == Status::PROXQP_SOLVED && qp.results.x.allFinite() && std::isfinite(info.pri_res) &&
     std::isfinite(info.dua_res))
  {
    result_.status = StepStatus::success;
    result_.solution = qp.results.x;
    return result_;
  }

  // Never publish the closest feasible point, an unconverged iterate or a stale command.
  const bool infeasible =
      info.status == Status::PROXQP_PRIMAL_INFEASIBLE || info.status == Status::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE;
  result_.status = infeasible ? StepStatus::infeasible : StepStatus::numerical_failure;
  result_.solution.resize(0);
  qp.cleanup();
  return result_;
}
}  // namespace robot_solver_interface::moveit
