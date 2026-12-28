#include <mobile_manipulator_wbc_ik_solver/moveit/qp/proxqp_solver.hpp>

#include <gtest/gtest.h>

#include <array>
#include <fstream>
#include <limits>
#include <unistd.h>

namespace
{
using namespace robot_solver_interface;
using namespace robot_solver_interface::moveit;

QpProblem tracking_problem()
{
  QpProblemBuilder builder;
  builder.reset(2, 1, 1);
  builder.add_task({ Eigen::Matrix2d::Identity(), Eigen::Vector2d(2., 0.), 1., 0 });
  builder.add_equality_constraint(Eigen::RowVector2d(1., 1.), Eigen::VectorXd::Ones(1));
  builder.add_constraint(
      { Eigen::RowVector2d(1., 0.), Eigen::VectorXd::Constant(1, -.5), Eigen::VectorXd::Constant(1, .25) });
  return builder.problem();
}

TEST(QpSolver, FactoryReadsBackendAndOptionsAndRejectsInvalidConfigurations)
{
  auto preset = make_qp_solver();
  EXPECT_NE(dynamic_cast<ProxQpSolver*>(preset.get()), nullptr);
  const auto path = std::filesystem::path(testing::TempDir()) / ("wbc_qp_" + std::to_string(getpid()) + ".yaml");
  auto write = [&](const std::string& config) {
    std::ofstream file(path);
    file << "whole_body_tracking:\n  qp_solver: " << config << "\n";
    ASSERT_TRUE(file.good());
  };
  write("{type: unknown}");
  EXPECT_THROW(make_qp_solver(path), std::invalid_argument);
  write("{type: proxqp}");
  EXPECT_THROW(make_qp_solver(path), std::invalid_argument);
  write("{type: proxqp, proxqp: {eps_abs: 0, eps_rel: 0, max_iter: 100, warm_start: true, verbose: false}}");
  EXPECT_THROW(make_qp_solver(path), std::invalid_argument);
  write("{type: proxqp, proxqp: {eps_abs: 1.0e-8, eps_rel: 0, max_iter: 100, warm_start: false, verbose: false}}");
  auto solver = make_qp_solver(path);
  std::filesystem::remove(path);
  solver->initialize(2, 1, 1);
  const auto qp = tracking_problem();
  ASSERT_EQ(solver->solve(qp).status, StepStatus::success);
  const auto& result = solver->solve(qp);
  EXPECT_EQ(result.status, StepStatus::success);
  EXPECT_FALSE(result.warm_started);
  EXPECT_LE(result.primal_residual, 1.e-8);
}

TEST(QpSolver, UpdatesEveryMatrixAndClearsWarmStartOnReset)
{
  ProxQpSolver solver({ 1.e-8, 0., 100, true, false });
  auto qp = tracking_problem();
  EXPECT_EQ(solver.solve(qp).status, StepStatus::invalid_input);
  EXPECT_THROW(solver.initialize(0, 1, 1), std::invalid_argument);
  solver.initialize(2, 1, 1);
  const auto& first = solver.solve(qp);
  ASSERT_EQ(first.status, StepStatus::success);
  EXPECT_FALSE(first.warm_started);
  EXPECT_TRUE(first.solution.isApprox(Eigen::Vector2d(.25, .75), 1.e-6));
  EXPECT_GT(first.iterations, 0);
  EXPECT_LE(first.primal_residual, 1.e-8);
  EXPECT_LE(first.dual_residual, 1.e-8);
  const auto* storage = first.solution.data();

  qp.H << 2., 0., 0., 1.;
  qp.g << -1., 0.;
  qp.A << 1., -1.;
  qp.b << .1;
  qp.C << 0., 1.;
  qp.lower << .4;
  qp.upper << .7;
  const auto& next = solver.solve(qp);
  ASSERT_EQ(next.status, StepStatus::success);
  EXPECT_TRUE(next.warm_started);
  EXPECT_EQ(next.solution.data(), storage);
  EXPECT_TRUE(next.solution.isApprox(Eigen::Vector2d(.5, .4), 1.e-6));
  solver.reset();
  qp.lower << -std::numeric_limits<double>::infinity();
  const auto& cold = solver.solve(qp);
  ASSERT_EQ(cold.status, StepStatus::success);
  EXPECT_FALSE(cold.warm_started);
  EXPECT_TRUE(cold.solution.isApprox(Eigen::Vector2d(1.1 / 3., .8 / 3.), 1.e-6));
}

TEST(QpSolver, RejectsStaleResultsAndRecoversAfterInfeasibility)
{
  ProxQpSolver solver({ 1.e-7, 0., 100, true, false });
  solver.initialize(2, 1, 1);
  auto qp = tracking_problem();
  ASSERT_EQ(solver.solve(qp).status, StepStatus::success);
  qp.A << 1., 0.;  // x = 1 contradicts x <= 0.25.
  const auto& failed = solver.solve(qp);
  EXPECT_EQ(failed.status, StepStatus::infeasible);
  EXPECT_EQ(failed.solution.size(), 0);
  qp.A << 1., 1.;
  const auto& recovered = solver.solve(qp);
  EXPECT_EQ(recovered.status, StepStatus::success);
  EXPECT_FALSE(recovered.warm_started);
  qp.lower[0] = 1.;
  const auto& invalid = solver.solve(qp);
  EXPECT_EQ(invalid.status, StepStatus::invalid_input);
  EXPECT_EQ(invalid.solution.size(), 0);
  qp.lower[0] = 0.;
  qp.g[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(solver.solve(qp).status, StepStatus::invalid_input);
  solver.initialize(2, 0, 0);
  EXPECT_EQ(solver.solve(tracking_problem()).status, StepStatus::invalid_input);
  QpProblemBuilder builder;
  builder.reset(2);
  builder.add_task({ Eigen::Matrix2d::Identity(), Eigen::Vector2d(1., 2.), 1., 0 });
  const auto& unconstrained = solver.solve(builder.problem());
  ASSERT_EQ(unconstrained.status, StepStatus::success);
  EXPECT_TRUE(unconstrained.solution.isApprox(Eigen::Vector2d(1., 2.), 1.e-6));
}

TEST(QpSolver, RechecksWarmStartAgainstChangingCoupledBounds)
{
  QpProblem qp;
  qp.H = Eigen::Matrix2d::Identity();
  qp.g = Eigen::Vector2d(-1., -1.);
  qp.A.resize(0, 2);
  qp.C.resize(3, 2);
  qp.C << 1., 0., 0., 1., 1., -1.;
  qp.lower = Eigen::Vector3d(.1, .1, -.01);
  qp.upper = Eigen::Vector3d(.2, .2, .01);
  ProxQpSolver solver({ 1.e-7, 0., 100, true, false });
  solver.initialize(2, 0, 3);
  ASSERT_EQ(solver.solve(qp).status, StepStatus::success);
  qp.upper.head<2>().setConstant(.15);
  const auto& tightened = solver.solve(qp);
  ASSERT_EQ(tightened.status, StepStatus::success);
  EXPECT_TRUE(tightened.warm_started);
  EXPECT_TRUE(tightened.solution.isApprox(Eigen::Vector2d(.15, .15), 1.e-5));
  // A previous solution inside both joint intervals does not prove feasibility of the new row.
  qp.C(2, 1) = 1.;
  const auto& rejected = solver.solve(qp);
  // ProxQP may reach its iteration limit before issuing an infeasibility certificate.
  EXPECT_TRUE(rejected.status == StepStatus::infeasible || rejected.status == StepStatus::numerical_failure);
  EXPECT_EQ(rejected.solution.size(), 0);
  qp.C(2, 1) = -1.;
  const auto& recovered = solver.solve(qp);
  EXPECT_EQ(recovered.status, StepStatus::success);
  EXPECT_FALSE(recovered.warm_started);
}

TEST(QpSolver, ConvergesOnNearlyOpposingBoundsAtAFeasibleHqpOrigin)
{
  // Projection into a task null space can leave two nearly opposite joint limits.
  // Here x <= 1e-4 and -x + .001 y <= 1e-4 together cap y at .2.
  QpProblem qp;
  qp.H = .01 * Eigen::Matrix2d::Identity();
  qp.g = Eigen::Vector2d(-.1, -.1);
  qp.A.resize(0, 2);
  qp.C.resize(3, 2);
  qp.C << 1., 0., -1., .001, 0., 1.;
  qp.lower = Eigen::Vector3d::Constant(-.1);
  qp.upper = Eigen::Vector3d(.0001, .0001, .3);
  ProxQpSolver solver({ 1.e-5, 0., 100, true, false });
  solver.initialize(2, 0, 3);
  const auto& result = solver.solve(qp);
  ASSERT_EQ(result.status, StepStatus::success);
  EXPECT_LE(result.primal_residual, 1.e-5);
  EXPECT_LE(result.dual_residual, 1.e-5);
  EXPECT_NEAR(result.solution[0], .0001, 1.e-5);
  EXPECT_NEAR(result.solution[1], .2, .02);

  // A tight active face through zero used to trigger a spurious infeasibility certificate.
  solver.reset();
  qp.C(1, 1) = .03;
  qp.upper.head<2>() << .00001, 0.;
  qp.g[1] = -1.;
  const auto& tight = solver.solve(qp);
  ASSERT_EQ(tight.status, StepStatus::success);
  EXPECT_LE(tight.primal_residual, 1.e-5);
  EXPECT_LE(tight.dual_residual, 1.e-5);

  // Restore the normal certificate check for a contradictory pair of upper bounds.
  qp.C.row(1) = -qp.C.row(0);
  qp.lower[1] = -.2;
  qp.upper[1] = -.1;
  EXPECT_EQ(solver.solve(qp).status, StepStatus::infeasible);

  // With x >= .1 written as a lower bound, ProxQP may hit the iteration limit
  // before certifying infeasibility. Neither outcome may return a command.
  qp.C.row(1) = qp.C.row(0);
  qp.lower[1] = .1;
  qp.upper[1] = .2;
  const auto& failed = solver.solve(qp);
  EXPECT_TRUE(failed.status == StepStatus::infeasible || failed.status == StepStatus::numerical_failure);
  EXPECT_EQ(failed.solution.size(), 0);
}

TEST(QpSolver, DoesNotReturnAnUnconvergedIterate)
{
  ProxQpSolver solver({ 1.e-12, 0., 1, true, false });
  solver.initialize(2, 1, 1);
  const auto& result = solver.solve(tracking_problem());
  EXPECT_EQ(result.status, StepStatus::numerical_failure);
  EXPECT_EQ(result.solution.size(), 0);
}

TEST(QpSolver, IndependentLevelsPreserveTheAchievedTaskOutput)
{
  const std::array tasks{ LinearizedTask{ Eigen::RowVector2d(1., 1.), Eigen::VectorXd::Constant(1, 2.), 1., 0 },
                          LinearizedTask{ Eigen::Matrix2d::Identity(), Eigen::Vector2d(0., .5), 1., 1 } };
  const MobileManipulatorWbcVelocityConstraint bounds{ Eigen::RowVector2d(1., 1.), Eigen::VectorXd::Constant(1, -1.),
                                                       Eigen::VectorXd::Ones(1) };
  const ProxQpSolver::Settings settings{ 1.e-8, 0., 100, true, false };
  ProxQpSolver primary(settings), secondary(settings);
  primary.initialize(2, 0, 1);
  secondary.initialize(2, 1, 1);
  QpProblemBuilder builder;
  builder.reset(2, 0, 1);
  builder.add_tasks(tasks, 0);
  builder.add_constraint(bounds);
  const auto& first = primary.solve(builder.problem());
  ASSERT_EQ(first.status, StepStatus::success);
  EXPECT_NEAR(first.solution.sum(), 1., 1.e-7);

  builder.reset(2, 1, 1);
  builder.add_tasks(tasks, 1);
  builder.add_constraint(bounds);
  builder.add_task_lock(tasks[0], first.solution);
  const auto& second = secondary.solve(builder.problem());
  ASSERT_EQ(second.status, StepStatus::success);
  EXPECT_FALSE(second.warm_started);
  EXPECT_NEAR(second.solution.sum(), first.solution.sum(), 1.e-7);
  EXPECT_TRUE(second.solution.isApprox(Eigen::Vector2d(.25, .75), 1.e-6));
}
}  // namespace
