#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_problem_builder.hpp>

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace
{
using namespace robot_solver_interface;
using namespace robot_solver_interface::moveit;

TEST(QpProblemBuilder, AccumulatesWeightsOnceAndSelectsPriorityZero)
{
  const std::array tasks{ LinearizedTask{ Eigen::RowVector2d(1., -2.), Eigen::VectorXd::Constant(1, 3.), 2., 0 },
                          LinearizedTask{ Eigen::Matrix2d::Identity(), Eigen::Vector2d(-2., 4.), .5, 1 } };
  QpProblemBuilder builder;
  builder.reset(2);
  builder.add_tasks(tasks);
  const auto& qp = builder.problem();
  Eigen::Matrix2d H;
  H << 2.5, -4., -4., 8.5;
  EXPECT_TRUE(qp.H.isApprox(H));
  EXPECT_TRUE(qp.g.isApprox(Eigen::Vector2d(-5., 10.)));
  EXPECT_EQ(qp.A.rows(), 0);
  EXPECT_EQ(qp.C.rows(), 0);
  EXPECT_EQ(qp.A.cols(), 2);
  EXPECT_EQ(qp.C.cols(), 2);

  builder.reset(2);
  builder.add_tasks(tasks, 0);
  EXPECT_TRUE(builder.problem().H.isApprox(H - .5 * Eigen::Matrix2d::Identity()));
  EXPECT_TRUE(builder.problem().g.isApprox(Eigen::Vector2d(-6., 12.)));
}

TEST(QpProblemBuilder, SeparatesEqualitiesKeepsOneSidedBoundsAndLocksAchievedOutput)
{
  constexpr double inf = std::numeric_limits<double>::infinity();
  Eigen::Matrix<double, 3, 2> matrix;
  matrix << 1., 0., 1., 1., 0., 1.;
  const MobileManipulatorWbcVelocityConstraint bounds{ matrix, Eigen::Vector3d(-inf, .2, -.5),
                                                       Eigen::Vector3d(.3, .2, inf) };
  const LinearizedTask task{ Eigen::RowVector2d(1., -1.), Eigen::VectorXd::Constant(1, 8.), 3., 0 };
  QpProblemBuilder builder;
  builder.reset(2);
  builder.add_constraint(bounds);
  builder.add_task_lock(task, Eigen::Vector2d(.25, -.05));
  builder.add_equality_constraint(Eigen::RowVector2d(2., 0.), Eigen::VectorXd::Constant(1, .5));
  builder.add_constraint({ Eigen::RowVector2d(1., 2.), Eigen::VectorXd::Zero(1), Eigen::VectorXd::Ones(1) });
  const auto& qp = builder.problem();
  Eigen::Matrix<double, 3, 2> A, C;
  A << 1., 1., 1., -1., 2., 0.;
  C << 1., 0., 0., 1., 1., 2.;
  EXPECT_TRUE(qp.A.isApprox(A));
  EXPECT_TRUE(qp.b.isApprox(Eigen::Vector3d(.2, .3, .5)));
  EXPECT_TRUE(qp.C.isApprox(C));
  EXPECT_EQ(qp.lower, Eigen::Vector3d(-inf, -.5, 0.));
  EXPECT_EQ(qp.upper, Eigen::Vector3d(.3, inf, 1.));
  EXPECT_TRUE(qp.H.isZero());
  EXPECT_TRUE(qp.g.isZero());
}

TEST(QpProblemBuilder, FixedDimensionsReuseStorageAndRejectIncompleteOrExcessRows)
{
  const LinearizedTask task{ Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), 2., 1 };
  MobileManipulatorWbcVelocityConstraint bounds{ Eigen::Matrix2d::Identity(), Eigen::Vector2d(0., -1.),
                                                 Eigen::Vector2d(0., 1.) };
  QpProblemBuilder builder;
  builder.reset(2, 1, 1);
  builder.add_task(task);
  builder.add_constraint(bounds);
  const auto* H = builder.problem().H.data();
  const auto* A = builder.problem().A.data();
  const auto* C = builder.problem().C.data();
  EXPECT_THROW(builder.add_constraint(bounds), std::length_error);
  builder.reset(2, 1, 1);
  EXPECT_THROW(builder.problem(), std::logic_error);
  bounds.lower[0] = bounds.upper[0] = .4;
  builder.add_constraint(bounds);
  const auto& qp = builder.problem();
  EXPECT_EQ(qp.H.data(), H);
  EXPECT_EQ(qp.A.data(), A);
  EXPECT_EQ(qp.C.data(), C);
  EXPECT_TRUE(qp.H.isZero());
  EXPECT_TRUE(qp.g.isZero());
  EXPECT_DOUBLE_EQ(qp.b[0], .4);
  builder.reset(3);
  EXPECT_EQ(builder.problem().H.rows(), 3);
  EXPECT_EQ(builder.problem().b.size(), 0);
  EXPECT_EQ(builder.problem().lower.size(), 0);
}

TEST(QpProblemBuilder, RejectsMalformedInputsBeforeAppending)
{
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  QpProblemBuilder builder;
  EXPECT_THROW(builder.problem(), std::logic_error);
  EXPECT_THROW(builder.reset(0), std::invalid_argument);
  EXPECT_THROW(builder.reset(2, -1, 0), std::invalid_argument);
  builder.reset(2);
  LinearizedTask task{ Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), 1., 0 };
  EXPECT_THROW(builder.add_task_lock(task, Eigen::Vector3d::Ones()), std::invalid_argument);
  EXPECT_THROW(builder.add_task_lock(task, Eigen::Vector2d(0., nan)), std::invalid_argument);
  EXPECT_THROW(builder.add_equality_constraint(task.A, Eigen::Vector3d::Zero()), std::invalid_argument);
  task.weight = 0.;
  EXPECT_THROW(builder.add_task(task), std::invalid_argument);
  task.weight = 1.;
  task.A(0, 0) = nan;
  EXPECT_THROW(builder.add_task(task), std::invalid_argument);
  MobileManipulatorWbcVelocityConstraint bounds{ Eigen::Matrix2d::Identity(), Eigen::Vector2d(1., 0.),
                                                 Eigen::Vector2d::Zero() };
  EXPECT_THROW(builder.add_constraint(bounds), std::invalid_argument);
  bounds.lower[0] = nan;
  EXPECT_THROW(builder.add_constraint(bounds), std::invalid_argument);
  bounds.lower = Eigen::Vector3d::Zero();
  EXPECT_THROW(builder.add_constraint(bounds), std::invalid_argument);
  EXPECT_TRUE(builder.problem().H.isZero());
  EXPECT_EQ(builder.problem().A.rows(), 0);
  EXPECT_EQ(builder.problem().C.rows(), 0);
}
}  // namespace
