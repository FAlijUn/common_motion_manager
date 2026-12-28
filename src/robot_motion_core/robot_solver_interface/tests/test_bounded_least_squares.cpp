#include <differential_ik_solver/moveit/bounded_least_squares.hpp>
#include <gtest/gtest.h>
#include <limits>
#include <random>

using robot_solver_interface::moveit::detail::bounded_least_squares;

TEST(BoundedIk, SaturatedRedundantJointTransfersMotionToOtherJoints)
{
  Eigen::MatrixXd j(2, 3);
  j << 1, 1, 0, 0, 0, 1;
  const Eigen::Vector2d desired(0.01, -0.004);
  Eigen::Vector3d lower(-0.02, -0.02, -0.02), upper(0.0, 0.02, 0.02);
  const auto result = bounded_least_squares(j, desired, lower, upper);
  EXPECT_NEAR(result.delta[0], 0.0, 1e-12);
  EXPECT_NEAR(result.delta[1], 0.01, 1e-8);
  EXPECT_NEAR(result.delta[2], -0.004, 1e-8);
  EXPECT_LT((j * result.delta - desired).norm(), 1e-8);
  // The same joint is allowed to leave its upper limit in the negative direction.
  const auto retreat = bounded_least_squares(j, -desired, lower, upper);
  EXPECT_LT(retreat.delta[0], 0.0);
}

TEST(BoundedIk, MultipleBoundsAndUnreachableDirectionRetainFeasibleMotion)
{
  const Eigen::Matrix3d j = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d lower(-0.01, 0, -0.01), upper(0, 0.01, 0.003);
  const auto result = bounded_least_squares(j, Eigen::Vector3d(0.1, -0.1, 0.02), lower, upper);
  EXPECT_NEAR(result.delta[0], 0, 1e-12);
  EXPECT_NEAR(result.delta[1], 0, 1e-12);
  EXPECT_NEAR(result.delta[2], 0.003, 1e-12);
  const auto held = bounded_least_squares(j, Eigen::Vector3d::Ones(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  EXPECT_EQ(held.delta.norm(), 0);
}

TEST(BoundedIk, CoupledProblemsSatisfyOptimalityAndRespectEveryBound)
{
  std::mt19937 generator(107);
  std::normal_distribution<double> normal;
  // Verify KKT optimality, including cases needing release of an earlier active bound.
  for(int trial = 0; trial < 100; ++trial)
  {
    Eigen::MatrixXd j(6, 7);
    for(auto& v : j.reshaped())
    {
      v = normal(generator);
    }
    if(trial % 3 == 0)
    {
      j.col(6) = j.col(0);  // Rank deficiency/redundancy.
    }
    Eigen::VectorXd desired(6), lower(7), upper(7);
    for(auto& v : desired)
    {
      v = normal(generator) * 0.03;
    }
    for(int i = 0; i < 7; ++i)
    {
      lower[i] = -std::abs(normal(generator)) * 0.01;
      upper[i] = std::abs(normal(generator)) * 0.01;
    }
    upper[trial % 7] = 0;
    const auto result = bounded_least_squares(j, desired, lower, upper);
    ASSERT_TRUE(result.delta.allFinite());
    EXPECT_TRUE((result.delta.array() >= lower.array()).all());
    EXPECT_TRUE((result.delta.array() <= upper.array()).all());
    const double ridge = 1e-8 * std::max(1.0, j.squaredNorm());
    const Eigen::VectorXd gradient = j.transpose() * (j * result.delta - desired) + ridge * result.delta;
    for(int i = 0; i < 7; ++i)
    {
      if(std::abs(result.delta[i] - lower[i]) < 1e-10)
      {
        EXPECT_GE(gradient[i], -1e-8) << trial << ":" << i;
      }
      else if(std::abs(result.delta[i] - upper[i]) < 1e-10)
      {
        EXPECT_LE(gradient[i], 1e-8) << trial << ":" << i;
      }
      else
      {
        EXPECT_NEAR(gradient[i], 0, 1e-8) << trial << ":" << i;
      }
    }
    EXPECT_LE((j * result.delta - desired).squaredNorm() + ridge * result.delta.squaredNorm(),
              desired.squaredNorm() + 1e-12);
  }
}

TEST(BoundedIk, InvalidProblemsRejectWithoutCommands)
{
  Eigen::Matrix2d j = Eigen::Matrix2d::Identity();
  const Eigen::Vector2d desired(0.01, 0.02), lower(-0.01, -0.01), upper(0.01, 0.01);
  EXPECT_THROW(bounded_least_squares(j, desired, Eigen::Vector2d(0.1, -0.1), upper), std::invalid_argument);
  j(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(bounded_least_squares(j, desired, lower, upper), std::invalid_argument);
}
