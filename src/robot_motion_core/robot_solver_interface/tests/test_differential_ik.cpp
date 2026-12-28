#include <differential_ik_solver/differential_ik_solver.hpp>
#include <differential_ik_solver/curobo/curobo_differential_ik.hpp>
#include <robot_kinematics_interface/kinematics.hpp>
#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <robot_kinematics_interface/curobo/kinematics.hpp>
#include <curobo_robot_runtime/differential_ik.h>
#include <cuda_runtime_api.h>
#include <gtest/gtest.h>
#include <array>
#include <limits>

namespace
{
using namespace robot_solver_interface;
using Eigen::VectorXd;
using robot_kinematics_interface::FrameKinematics;
using robot_kinematics_interface::KinematicsInterface;

// Two orthogonal slides, deliberately selected in reverse order with one passive joint.
class Slides final : public KinematicsInterface
{
public:
  Slides() : KinematicsInterface({"x", "passive", "y"}, {"tip"}, {{"y", "x"}, {"tip"}}) {}
  double y_scale = 1.;

private:
  void compute(Eigen::Ref<const VectorXd> q, std::span<FrameKinematics> out) override
  {
    out[0].root_T_tcp = Eigen::Isometry3d::Identity();
    out[0].root_T_tcp.translation() = Eigen::Vector3d(q[0], y_scale * q[2], 0.);
    out[0].jacobian.setZero();
    out[0].jacobian(1, 0) = y_scale;
    out[0].jacobian(0, 1) = 1.;
  }
};

JointLimits limits(int n)
{
  auto ones = VectorXd::Ones(n);
  return {-ones, ones, -2. * ones, 2. * ones, -10. * ones, 10. * ones};
}

TEST(DifferentialIk, PoseFeedbackRespectsActiveOrderAndConverges)
{
  Slides kin;
  auto bounds = limits(2);
  CartesianTarget target;
  target.root_T_tcp = Eigen::Isometry3d::Identity();
  target.root_T_tcp->translation() = Eigen::Vector3d(0.2, -0.1, 0.);
  for(auto strategy : {"jacobian_pseudoinverse", "damped_least_squares"})
  {
    auto solver = make_differential_ik_solver(strategy);
    DifferentialIkRequest req{VectorXd::Zero(3), {}, VectorXd::Zero(2), 0.01, {&target, 1}, bounds};
    for(int i = 0; i < 180; ++i)
    {
      const auto result = solver->step(kin, req);
      ASSERT_EQ(result.status, StepStatus::success) << i;
      EXPECT_LE((result.dq_cmd - req.dq_last_accepted).cwiseAbs().maxCoeff(), 0.10000001);
      req.q_seed[0] = result.q_cmd[1];
      req.q_seed[2] = result.q_cmd[0];
      req.dq_last_accepted = result.dq_cmd;
    }
    EXPECT_NEAR(req.q_seed[0], 0.2, 0.006);
    EXPECT_NEAR(req.q_seed[2], -0.1, 0.006);
  }
}

TEST(DifferentialIk, JointLimitsFailureAndMeasuredFeedback)
{
  Slides kin;
  auto bounds = limits(2);
  bounds.q_max[1] = 0.;
  CartesianTarget target;
  target.feedforward_twist.head<2>().setOnes();
  DifferentialIkRequest req{VectorXd::Zero(3), {}, VectorXd::Zero(2), 0.01, {&target, 1}, bounds};
  for(auto strategy : {"jacobian_pseudoinverse", "damped_least_squares"})
  {
    auto solver = make_differential_ik_solver(strategy);
    auto ok = solver->step(kin, req);
    ASSERT_EQ(ok.status, StepStatus::success);
    EXPECT_NEAR(ok.q_cmd[1], 0., 1e-12);
    EXPECT_GT(ok.q_cmd[0], 0.);
    auto impossible = req;
    impossible.dq_last_accepted[1] = 1.;
    auto result = solver->step(kin, impossible);
    EXPECT_EQ(result.status, StepStatus::infeasible);
    EXPECT_EQ(result.q_cmd.size(), 0);
    auto disturbed = req;
    disturbed.q_measured = VectorXd::Constant(3, 2.);
    EXPECT_EQ(solver->step(kin, disturbed).status, StepStatus::infeasible);
  }
}

TEST(DifferentialIk, CommandMarginAllowsHoldAndRetreatAtBothEnds)
{
  Slides kin;
  auto bounds = limits(2);
  bounds.command_margin = VectorXd::Zero(2);
  bounds.command_margin[0] = .03;  // y; the other active slide keeps its full range.
  for(auto strategy : {"jacobian_pseudoinverse", "damped_least_squares"})
  {
    const auto solver = make_differential_ik_solver(strategy);
    for(double sign : {-1., 1.})
    {
      CartesianTarget target;
      target.feedforward_twist[1] = sign;
      DifferentialIkRequest req{VectorXd::Zero(3), {}, VectorXd::Zero(2), .01, {&target, 1}, bounds};
      for(double distance : {.9699, .985})
      {
        req.q_seed[2] = sign * distance;
        req.q_measured = req.q_seed;
        const auto outward = solver->step(kin, req);
        ASSERT_EQ(outward.status, StepStatus::success);
        EXPECT_NEAR(sign * outward.q_cmd[0], std::max(.97, distance), 1.e-9);
      }
      target.feedforward_twist[1] = -sign;
      const auto inward = solver->step(kin, req);
      ASSERT_EQ(inward.status, StepStatus::success);
      EXPECT_LT(sign * inward.q_cmd[0], .985);
      (*req.q_measured)[2] = 2. * sign;
      EXPECT_EQ(solver->step(kin, req).status, StepStatus::infeasible);
    }
  }
}

TEST(DifferentialIk, RankDeficiencyAndInvalidInput)
{
  Slides kin;
  auto bounds = limits(2);
  kin.y_scale = 0.;
  CartesianTarget target;
  target.feedforward_twist[0] = 0.5;
  DifferentialIkRequest req{VectorXd::Zero(3), {}, VectorXd::Zero(2), 0.01, {&target, 1}, bounds};
  auto pinv = make_differential_ik_solver("jacobian_pseudoinverse");
  auto dls = make_differential_ik_solver("damped_least_squares");
  auto held = pinv->step(kin, req);
  ASSERT_EQ(held.status, StepStatus::success);
  EXPECT_TRUE(held.dq_cmd.isZero());
  auto bounded = dls->step(kin, req);
  ASSERT_EQ(bounded.status, StepStatus::success);
  EXPECT_GT(bounded.dq_cmd[1], 0.);
  EXPECT_NEAR(bounded.dq_cmd[0], 0., 1e-12);
  req.dt_seconds = 0.;
  EXPECT_EQ(dls->step(kin, req).status, StepStatus::invalid_input);
  req.dt_seconds = 0.01;
  req.targets = {};
  EXPECT_EQ(dls->step(kin, req).status, StepStatus::invalid_input);
  req.targets = {&target, 1};
  target.feedforward_twist[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(pinv->step(kin, req).status, StepStatus::invalid_input);
  EXPECT_THROW(make_differential_ik_solver("unknown"), std::invalid_argument);
}

TEST(DifferentialIk, PostureUsesOnlyRedundantDirectionsWithinAccelerationBounds)
{
  Slides kin;
  kin.y_scale = 0.;  // The first active coordinate has no influence on the TCP.
  auto bounds = limits(2);
  CartesianTarget target;
  DifferentialIkRequest req{VectorXd::Zero(3), {}, VectorXd::Zero(2), 0.01, {&target, 1}, bounds};
  req.posture_reference = VectorXd::Ones(2);
  auto solver = make_differential_ik_solver("damped_least_squares");
  auto result = solver->step(kin, req);
  ASSERT_EQ(result.status, StepStatus::success);
  EXPECT_NEAR(result.dq_cmd[0], 0.1, 1e-12);
  EXPECT_NEAR(result.dq_cmd[1], 0., 1e-12);
  req.posture_reference = VectorXd::Ones(1);
  EXPECT_EQ(solver->step(kin, req).status, StepStatus::invalid_input);
}

TEST(DifferentialIk, TwoTargetsFollowConfiguredFrameOrderInRootAxes)
{
  class Arms final : public KinematicsInterface
  {
  public:
    Arms() : KinematicsInterface({"left", "right"}, {}, {{"left", "right"}, {"right_tip", "left_tip"}}) {}
  private:
    void compute(Eigen::Ref<const VectorXd> q, std::span<FrameKinematics> frames) override
    {
      for(int i = 0; i < 2; ++i)
      {
        auto& frame = frames[i];
        frame.root_T_tcp = Eigen::Isometry3d::Identity();
        frame.root_T_tcp.linear() = Eigen::AngleAxisd(q[1 - i], Eigen::Vector3d::UnitZ()).toRotationMatrix();
        frame.jacobian.setZero();
        frame.jacobian(5, 1 - i) = 1.;
      }
    }
  } kin;
  std::array<CartesianTarget, 2> targets;
  targets[0].root_T_tcp = Eigen::Isometry3d(Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()));
  targets[1].feedforward_twist[5] = 0.4;
  const auto bounds = limits(2);
  DifferentialIkRequest request{VectorXd::Zero(2), {}, VectorXd::Zero(2), 0.01, targets, bounds};
  for(auto strategy : {"jacobian_pseudoinverse", "damped_least_squares"})
  {
    auto result = make_differential_ik_solver(strategy)->step(kin, request);
    ASSERT_EQ(result.status, StepStatus::success);
    EXPECT_NEAR(result.dq_cmd[0], 0.1, 1e-8);
    EXPECT_NEAR(result.dq_cmd[1], -0.1, 1e-8);
  }
}

TEST(DifferentialLm, ReplaysWithNewGoalVelocityAndBounds)
{
  int devices = 0;
  const auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || status == cudaErrorInsufficientDriver || (status == cudaSuccess && !devices))
  {
    GTEST_SKIP();
  }
  ASSERT_EQ(status, cudaSuccess);
  robot_model_interface::RobotDescription slide{{}, R"(
    <robot name="slide"><link name="base"/><link name="tip"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="tip"/><axis xyz="1 0 0"/>
      <limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>)", "slide"};
  auto kin = robot_kinematics_interface::make_curobo_kinematics(slide, 0, {{"x"}, {"tip"}});
  auto lm = robot_kinematics_interface::make_curobo_differential_ik(*kin);
  ::curobo::robot::DifferentialIk::Goal goal{{0.04F, 0.F, 0.F}, {1.F, 0.F, 0.F, 0.F}, 1};
  // For one slide the exact optimum is (10000*x_goal + velocity/dt)/(10000 + 1/dt + 1/dt²).
  for(float speed : {0.F, 0.5F, -0.5F})
  {
    const auto q = lm->solve({0.F}, {speed}, {-0.1F}, {0.1F}, {goal});
    ASSERT_EQ(q.size(), 1u);
    EXPECT_NEAR(q[0], (10000.F*goal.position[0] + 10.F*speed) / 10110.F, 2.e-6F);
    goal.position[0] *= -1.F;
  }
  goal.position[0] = 0.4F;
  EXPECT_NEAR(lm->solve({0.F}, {0.F}, {-0.1F}, {0.03F}, {goal}).at(0), 0.03F, 2.e-6F);
  EXPECT_FLOAT_EQ(lm->solve({0.02F}, {0.5F}, {0.02F}, {0.02F}, {goal}).at(0), 0.02F);

  ::curobo::robot::DifferentialIkConfig config;
  config.optimization_dt = 0.2F;
  config.position_weight = 100.F;
  config.velocity_weight = 2.F;
  config.acceleration_weight = 3.F;
  auto tuned = robot_kinematics_interface::make_curobo_differential_ik(*kin, config);
  goal.position[0] = 0.04F;
  // Weighted slide objective with dt=0.2 has curvature 100 + 2/0.2 + 3/0.2².
  EXPECT_NEAR(tuned->solve({0.F}, {0.5F}, {-0.1F}, {0.1F}, {goal}).at(0), (4.F + 7.5F) / 185.F, 2.e-6F);
}
TEST(CuRoboServo, BrakesRightWristWithinLeadWithVariableControlPeriods)
{
  int devices = 0;
  const auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || status == cudaErrorInsufficientDriver || (status == cudaSuccess && !devices))
  {
    GTEST_SKIP();
  }
  ASSERT_EQ(status, cudaSuccess);
  auto config = robot_common::load_robot_config();
  config.motion_backend = "curobo";
  config.end_effector = "gripper";
  auto backend = robot_motion_backend_factory::RobotMotionBackendFactory().load_backend(
      config, {{"Joint_R_Wrist_Y"}, {"Link_R_Wrist_Y"}});
  auto& kin = backend->kinematics();
  robot_solver_interface::curobo::CuRoboDifferentialIk solver(kin);
  const auto wrist = kin.active_indices().front();
  VectorXd measured = VectorXd::Zero(kin.full_joint_names().size());
  auto bounds = limits(1);
  bounds.q_min[0] = -.25;
  bounds.q_max[0] = 1.1;
  bounds.dq_min[0] = -3.;
  bounds.dq_max[0] = 3.;
  bounds.ddq_min[0] = -50.;
  bounds.ddq_max[0] = 50.;
  CartesianTarget target;
  VectorXd goal = measured;
  goal[wrist] = .8;
  target.root_T_tcp = kin.evaluate(goal)[0].root_T_tcp;
  // The measured pose can enter the reserve; only the command is bounded.
  bounds.command_margin = VectorXd::Constant(1, .03);
  for(double sign : {-1., 1.})
  {
    const double hard = sign < 0 ? bounds.q_min[0] : bounds.q_max[0];
    measured[wrist] = hard - sign * .01;
    goal[wrist] = hard;
    target.root_T_tcp = kin.evaluate(goal)[0].root_T_tcp;
    DifferentialIkRequest margin_req{measured, measured, VectorXd::Zero(1), .01, {&target, 1}, bounds};
    margin_req.dq_measured = VectorXd::Zero(1);
    const auto held = solver.step(kin, margin_req);
    ASSERT_EQ(held.status, StepStatus::success);
    EXPECT_LE(sign * (held.q_cmd[0] - measured[wrist]), 1.e-9);
    goal[wrist] = hard - sign * .15;
    target.root_T_tcp = kin.evaluate(goal)[0].root_T_tcp;
    const auto inward = solver.step(kin, margin_req);
    ASSERT_EQ(inward.status, StepStatus::success);
    EXPECT_LT(sign * (inward.q_cmd[0] - measured[wrist]), 0.);
    (*margin_req.q_measured)[wrist] = hard + sign * .0003;
    EXPECT_EQ(solver.step(kin, margin_req).status, StepStatus::infeasible);
  }
  bounds.command_margin.resize(0);
  goal[wrist] = .8;
  target.root_T_tcp = kin.evaluate(goal)[0].root_T_tcp;
  // Recorded infeasible tick. There is still room for a legal jerk-limited braking command.
  measured[wrist] = -.00342587;
  DifferentialIkRequest req{measured, measured, VectorXd::Constant(1, 1.7627), .0100661, {&target, 1}, bounds};
  req.q_seed[wrist] = .0157256;
  req.dq_measured = req.dq_last_accepted;
  req.ddq_last_accepted = VectorXd::Constant(1, 10.4831);
  req.max_command_lead = .07;
  const auto recovered = solver.step(kin, req);
  ASSERT_EQ(recovered.status, StepStatus::success);
  EXPECT_NEAR(recovered.dq_cmd[0], 1.7627 + req.dt_seconds * (10.4831 - 500. * req.dt_seconds), 1e-8);
  EXPECT_LE(recovered.q_cmd[0] - measured[wrist], req.max_command_lead);

  req.q_seed[wrist] = measured[wrist] + req.max_command_lead;
  EXPECT_EQ(solver.step(kin, req).status, StepStatus::infeasible);  // No room for even this tick.

  // Hold feedback still and reverse at each end of the lead envelope.
  req.q_seed = measured;
  req.dq_measured.setZero();
  req.dq_last_accepted.setZero();
  req.ddq_last_accepted.setZero();
  for(const double direction : {1., -1.})
  {
    goal[wrist] = direction > 0. ? .8 : -.24;
    target.root_T_tcp = kin.evaluate(goal)[0].root_T_tcp;
    for(int i = 0; i < 120; ++i)
    {
      req.dt_seconds = std::array{.008, .012, .010}[i % 3];
      const auto result = solver.step(kin, req);
      ASSERT_EQ(result.status, StepStatus::success) << i;
      const double acceleration = (result.dq_cmd[0] - req.dq_last_accepted[0]) / req.dt_seconds;
      EXPECT_LE(std::abs(result.q_cmd[0] - measured[wrist]), .07 + 1e-10);
      EXPECT_LE(std::abs(result.dq_cmd[0]), 3. + 1e-10);
      EXPECT_LE(std::abs(acceleration), 50. + 1e-9);
      EXPECT_LE(std::abs(acceleration - req.ddq_last_accepted[0]), 500. * req.dt_seconds + 1e-8);
      req.ddq_last_accepted[0] = acceleration;
      req.dq_last_accepted = result.dq_cmd;
      req.q_seed[wrist] = result.q_cmd[0];
    }
    EXPECT_GT(direction * (req.q_seed[wrist] - measured[wrist]), .069);
  }
}
class BackendStep : public testing::TestWithParam<std::string> {};
TEST_P(BackendStep, BothAlgorithmsUseSelectedWrist)
{
  auto config = robot_common::load_robot_config();
  config.motion_backend = GetParam();
  if(config.motion_backend == "curobo")
  {
    int devices = 0;
    const auto status = cudaGetDeviceCount(&devices);
    if(status == cudaErrorNoDevice || status == cudaErrorInsufficientDriver || (status == cudaSuccess && !devices))
    {
      GTEST_SKIP();
    }
    ASSERT_EQ(status, cudaSuccess);
  }
  robot_kinematics_interface::KinematicsSelection selection{{"Joint_L_Wrist_R"}, {"Link_L_Wrist_R"}};
  auto backend = robot_motion_backend_factory::RobotMotionBackendFactory().load_backend(config, selection);
  auto& kin = backend->kinematics();
  auto b = limits(1);
  CartesianTarget target;
  DifferentialIkRequest req{VectorXd::Zero(kin.full_joint_names().size()), {}, VectorXd::Zero(1),
                            0.01, {&target, 1}, b};
  target.feedforward_twist = 0.5 * kin.evaluate(req.q_seed)[0].jacobian.col(0);
  for(auto strategy : {"jacobian_pseudoinverse", "damped_least_squares"})
  {
    auto result = make_differential_ik_solver(strategy)->step(kin, req);
    ASSERT_EQ(result.status, StepStatus::success);
    EXPECT_NEAR(result.dq_cmd[0], 0.1, 1e-6);
    EXPECT_NEAR(result.q_cmd[0], 0.001, 1e-8);
  }
}
INSTANTIATE_TEST_SUITE_P(Motion, BackendStep, testing::Values("moveit", "curobo"));
}  // namespace
