#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/constraint/linearize_constraints.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_problem_builder.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/task/linearize_tasks.hpp>
#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hqp_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hybrid_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_wqp_ik_solver.hpp>
#include <differential_ik_solver/differential_ik_solver.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <tuple>
#include <type_traits>

namespace
{
using namespace robot_solver_interface;
using namespace robot_kinematics_interface;
namespace wbc_moveit = robot_solver_interface::moveit;

static_assert(!std::is_base_of_v<DifferentialIkSolver, MobileManipulatorWbcIkSolver>);

YAML::Node configured_constraints()
{
  const auto path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                    "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
  return YAML::LoadFile(path)["whole_body_tracking"]["constraints"];
}

class PlanarBase : public KinematicsInterface
{
public:
  int evaluations{ 0 };

  PlanarBase()
    : KinematicsInterface({ "Mock_Base_X", "Joint_L_Gripper_Opening", "Mock_Base_Y", "Mock_Base_Yaw" }, { "base" },
                          { { "Mock_Base_Y", "Mock_Base_Yaw", "Mock_Base_X" }, { "base" } })
  {
  }

private:
  void compute(Eigen::Ref<const Eigen::VectorXd> q, std::span<FrameKinematics> frames) override
  {
    ++evaluations;
    auto& frame = frames.front();
    frame.root_T_tcp = Eigen::Translation3d(q[0], q[2], 0.) * Eigen::AngleAxisd(q[3], Eigen::Vector3d::UnitZ());
    frame.jacobian.setZero();
    frame.jacobian(1, 0) = frame.jacobian(5, 1) = frame.jacobian(0, 2) = 1.;
  }
};

TEST(MobileManipulatorWbc, FactorySelectsMoveItStrategyWithoutProducingPlaceholderCommands)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  const MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  const JointLimits limits{};
  const MobileManipulatorWbcIkRequest request{ state, limits, .002, {} };
  auto check = [&]<typename Strategy>(std::string_view name, StepStatus expected) {
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", name);
    ASSERT_NE(dynamic_cast<Strategy*>(solver.get()), nullptr);
    const auto result = solver->step(model, request);
    EXPECT_EQ(result.status, expected);
    EXPECT_EQ(result.q_cmd.size(), 0);
    EXPECT_EQ(result.velocity_cmd.size(), 0);
  };
  check.operator()<wbc_moveit::MobileManipulatorWbcWqpIkSolver>("wqp", StepStatus::invalid_input);
  check.operator()<wbc_moveit::MobileManipulatorWbcHqpIkSolver>("hqp", StepStatus::invalid_input);
  check.operator()<wbc_moveit::MobileManipulatorWbcHybridIkSolver>("hybrid", StepStatus::not_implemented);
}

TEST(MobileManipulatorWbc, FactoryRejectsInvalidSelections)
{
  EXPECT_THROW(make_mobile_manipulator_wbc_ik_solver("unknown", "wqp"), std::invalid_argument);
  EXPECT_THROW(make_mobile_manipulator_wbc_ik_solver("moveit", "unknown"), std::invalid_argument);
  EXPECT_THROW(make_mobile_manipulator_wbc_ik_solver("curobo", "unknown"), std::invalid_argument);
  EXPECT_THROW(make_mobile_manipulator_wbc_ik_solver("curobo", "hybrid"), std::invalid_argument);
}

TEST(MobileManipulatorWbc, BodyVelocityAndJacobianRespectSelectedOrder)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  MobileManipulatorWbcState state{ Eigen::Vector4d(1., .03, 2., std::numbers::pi / 2.),
                                   Eigen::Vector4d(0., .01, .3, .1) };
  const auto frames = model.evaluate(state);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(model.tool_frames().front(), "base");
  EXPECT_EQ(model.active_joint_names().size(), 3u);
  EXPECT_TRUE(model.velocity().isApprox(Eigen::Vector3d(0., .1, .3)));
  const Eigen::Vector3d linear = (frames.front().jacobian * model.velocity()).head<3>();
  EXPECT_TRUE(linear.isApprox(Eigen::Vector3d(0., .3, 0.)));
  auto rates = model.velocity();
  model.to_joint_rates(rates);
  EXPECT_TRUE(rates.isApprox(Eigen::Vector3d(.3, .1, 0.)));
  state.dq_full.resize(3);
  EXPECT_THROW(model.evaluate(state), std::invalid_argument);
  EXPECT_THROW(model.velocity(), std::logic_error);
}

TEST(MobileManipulatorWbc, SmoothingUsesOnlyAcceptedVelocityInBothStrategies)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  const auto unit = Eigen::Vector3d::Ones();
  const JointLimits limits{ -unit, unit, -unit, unit, -10. * unit, 10. * unit };
  for(const auto* strategy : { "wqp", "hqp" })
  {
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", strategy);
    std::array tasks{ MobileManipulatorWbcTask{ RegularizationTask{ 3. }, 1., 2 } };
    MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks };
    request.velocity_last_accepted = Eigen::Vector3d(.2, 0., -.1);
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success);
    EXPECT_TRUE(result.velocity_cmd.isApprox(.75 * request.velocity_last_accepted, 1.e-4));
    tasks[0].target = RegularizationTask{};
    EXPECT_TRUE(solver->step(model, request).velocity_cmd.isZero(1.e-5));
    tasks[0].target = RegularizationTask{ -1. };
    EXPECT_EQ(solver->step(model, request).status, StepStatus::invalid_input);
  }
}

TEST(MobileManipulatorWbc, WqpWeightsAllPrioritiesIntegratesBodyRatesAndHandlesChangingConstraints)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", "wqp");
  MobileManipulatorWbcState state{ Eigen::Vector4d(1., .03, 2., std::numbers::pi / 2.),
                                   Eigen::Vector4d(0., 0., .02, 0.) };
  const auto unit = Eigen::Vector3d::Ones();
  const JointLimits limits{ -10. * unit, 10. * unit, -unit, unit, -unit, unit };
  using Task = MobileManipulatorWbcTask;
  const std::array tasks{ Task{ Task::BaseVelocity{ Eigen::Vector3d(.2, .1, .04) }, 3., 2 },
                          Task{ RegularizationTask{}, 1., 0 } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks };
  const auto first = solver->step(model, request);
  ASSERT_EQ(first.status, StepStatus::success);
  EXPECT_EQ(backend.evaluations, 1);
  // Active order is vy, wz, vx. The first vx is limited by measured vx + acceleration * dt.
  EXPECT_TRUE(first.velocity_cmd.isApprox(Eigen::Vector3d(.075, .03, .12), 2.e-4));
  EXPECT_NEAR(first.q_cmd[0], 2.012, 2.e-6);
  EXPECT_NEAR(first.q_cmd[1], std::numbers::pi / 2. + .003, 2.e-6);
  EXPECT_NEAR(first.q_cmd[2], .9925, 2.e-6);

  // The caller accepted a different velocity. It takes precedence over the warm start.
  request.velocity_last_accepted = Eigen::Vector3d(0., 0., -.04);
  const auto second = solver->step(model, request);
  ASSERT_EQ(second.status, StepStatus::success);
  EXPECT_EQ(backend.evaluations, 2);
  EXPECT_NEAR(second.velocity_cmd[2], .06, 1.1e-5);
  EXPECT_LE(second.velocity_cmd[2], .1 - .04);

  std::array extra{ MobileManipulatorWbcVelocityConstraint{
      Eigen::RowVector3d(1., 0., 1.), Eigen::VectorXd::Constant(1, .03), Eigen::VectorXd::Constant(1, .03) } };
  request.constraints = extra;
  const auto locked = solver->step(model, request);
  ASSERT_EQ(locked.status, StepStatus::success);
  EXPECT_NEAR(locked.velocity_cmd[0] + locked.velocity_cmd[2], .03, 1.1e-5);
  extra[0].lower[0] = extra[0].upper[0] = 1.;
  const auto failed = solver->step(model, request);
  EXPECT_EQ(failed.status, StepStatus::infeasible);
  EXPECT_EQ(failed.q_cmd.size(), 0);
  EXPECT_EQ(failed.velocity_cmd.size(), 0);
  request.constraints = {};
  solver->reset();
  EXPECT_EQ(solver->step(model, request).status, StepStatus::success);
  request.dt_seconds = 0.;
  EXPECT_EQ(solver->step(model, request).status, StepStatus::invalid_input);
  request.dt_seconds = .1;
  state.q_full[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(solver->step(model, request).status, StepStatus::invalid_input);
}

TEST(MobileManipulatorWbc, WqpReusesFixedDimensionsAndRejectsUnsafeBackendResults)
{
  struct TestSolver final : wbc_moveit::QpSolver
  {
    int initializations{ 0 };
    int resets{ 0 };
    wbc_moveit::QpResult result{ StepStatus::success, Eigen::Vector3d::Zero() };
    void initialize(Eigen::Index, Eigen::Index, Eigen::Index) override
    {
      ++initializations;
    }
    const wbc_moveit::QpResult& solve(const wbc_moveit::QpProblem&) override
    {
      return result;
    }
    void reset() override
    {
      ++resets;
    }
  };
  auto backend = std::make_unique<TestSolver>();
  auto& qp = *backend;
  wbc_moveit::MobileManipulatorWbcWqpIkSolver solver(std::move(backend));
  PlanarBase kin;
  MobileManipulatorWbcModel model(kin);
  const MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  const auto unit = Eigen::Vector3d::Ones();
  const JointLimits limits{ -unit, unit, -unit, unit, -unit, unit };
  const std::array tasks{ MobileManipulatorWbcTask{ RegularizationTask{} } };
  const std::array extra{ MobileManipulatorWbcVelocityConstraint{
      Eigen::RowVector3d(1., 0., 1.), Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1) } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks, extra, Eigen::Vector3d::Zero() };
  ASSERT_EQ(solver.step(model, request).status, StepStatus::success);
  ASSERT_EQ(solver.step(model, request).status, StepStatus::success);
  EXPECT_EQ(qp.initializations, 1);
  EXPECT_EQ(qp.resets, 0);
  auto check_rejected = [&](const Eigen::VectorXd& velocity) {
    qp.result.solution = velocity;
    const auto result = solver.step(model, request);
    EXPECT_EQ(result.status, StepStatus::numerical_failure);
    EXPECT_EQ(result.q_cmd.size(), 0);
    EXPECT_EQ(result.velocity_cmd.size(), 0);
  };
  check_rejected(Eigen::Vector2d::Zero());
  check_rejected(Eigen::Vector3d(0., std::numeric_limits<double>::quiet_NaN(), 0.));
  check_rejected(Eigen::Vector3d(0., .2, 0.));   // Acceleration bound.
  check_rejected(Eigen::Vector3d(.05, 0., 0.));  // Coupled equality.
  EXPECT_EQ(qp.resets, 4);
  request.constraints = {};
  qp.result.solution.setZero();
  EXPECT_EQ(solver.step(model, request).status, StepStatus::success);
  EXPECT_EQ(qp.initializations, 2);
}

TEST(MobileManipulatorWbc, HqpPreservesAchievedOutputsAndWeightsOnlyWithinOnePriority)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", "hqp");
  const MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  const auto unit = Eigen::Vector3d::Ones();
  const JointLimits limits{ -unit, unit, -unit, unit, -10. * unit, 10. * unit };
  using Task = MobileManipulatorWbcTask;
  const std::array tasks{ Task{ RegularizationTask{}, 100., 90 },
                          Task{ JointPostureTask{ Eigen::Vector2d(-.5, .2), { 2, 1 } }, 1., 20 },
                          Task{ JointPostureTask{ Eigen::Vector2d(.8, .2), { 2, 0 } }, 3., 4 },
                          Task{ JointPostureTask{ Eigen::VectorXd::Constant(1, -.2), { 0 } }, 1., 4 } };
  std::array extra{ MobileManipulatorWbcVelocityConstraint{
      Eigen::RowVector3d(0., 0., 1.), Eigen::VectorXd::Constant(1, -1.), Eigen::VectorXd::Constant(1, .3) } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks, extra };
  const auto result = solver->step(model, request);
  ASSERT_EQ(result.status, StepStatus::success);
  EXPECT_EQ(backend.evaluations, 1);
  // Priority 4 reaches vx = .3 at the bound and the weighted mean vy = .1.
  // Priority 20 can only change yaw. Priority 90 has no remaining freedom.
  const Eigen::Vector3d expected(.1, .2, .3);
  EXPECT_TRUE(result.velocity_cmd.isApprox(expected, 1.e-4)) << result.velocity_cmd.transpose();
  EXPECT_TRUE(result.q_cmd.isApprox(.1 * expected, 1.e-4));

  request.velocity_last_accepted = result.velocity_cmd;
  extra[0].matrix << 1., 1., 0.;
  extra[0].lower[0] = extra[0].upper[0] = .15;
  const auto coupled = solver->step(model, request);
  ASSERT_EQ(coupled.status, StepStatus::success);
  EXPECT_TRUE(coupled.velocity_cmd.isApprox(Eigen::Vector3d(.1, .05, .8), 1.e-4)) << coupled.velocity_cmd.transpose();
  extra[0].lower[0] = extra[0].upper[0] = 3.;
  const auto failed = solver->step(model, request);
  EXPECT_EQ(failed.status, StepStatus::infeasible);
  EXPECT_EQ(failed.velocity_cmd.size(), 0);
  EXPECT_EQ(failed.q_cmd.size(), 0);
}

TEST(MobileManipulatorWbc, HqpReusesLevelWorkspacesAndDiscardsPartialCommandsOnFailure)
{
  struct TestSolver final : wbc_moveit::QpSolver
  {
    int initializations{ 0 };
    int resets{ 0 };
    wbc_moveit::QpResult result;

    void initialize(Eigen::Index variables, Eigen::Index, Eigen::Index) override
    {
      ++initializations;
      result = { StepStatus::success, Eigen::VectorXd::Zero(variables) };
    }
    const wbc_moveit::QpResult& solve(const wbc_moveit::QpProblem&) override
    {
      return result;
    }
    void reset() override
    {
      ++resets;
    }
  };
  std::vector<TestSolver*> levels;
  wbc_moveit::MobileManipulatorWbcHqpIkSolver solver([&]() {
    auto qp = std::make_unique<TestSolver>();
    levels.push_back(qp.get());
    return qp;
  });
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  const MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  const auto unit = Eigen::Vector3d::Ones();
  const JointLimits limits{ -unit, unit, -unit, unit, -unit, unit };
  using Task = MobileManipulatorWbcTask;
  const std::array tasks{ Task{ JointPostureTask{ Eigen::VectorXd::Zero(1), { 2 } }, 1., 0 },
                          Task{ JointPostureTask{ Eigen::VectorXd::Zero(1), { 0 } }, 1., 1 },
                          Task{ RegularizationTask{}, 1., 2 } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks, {}, Eigen::Vector3d::Zero() };
  ASSERT_EQ(solver.step(model, request).status, StepStatus::success);
  ASSERT_EQ(levels.size(), 3u);
  for(std::size_t i = 0; i < levels.size(); ++i)
  {
    EXPECT_EQ(levels[i]->result.solution.size(), 3 - static_cast<Eigen::Index>(i));
  }
  levels[0]->result.solution[2] = .05;
  levels[2]->result.status = StepStatus::numerical_failure;
  const auto failed = solver.step(model, request);
  EXPECT_EQ(failed.status, StepStatus::numerical_failure);
  EXPECT_EQ(failed.q_cmd.size(), 0);
  EXPECT_EQ(failed.velocity_cmd.size(), 0);
  for(const auto* level : levels)
  {
    EXPECT_GT(level->resets, 0);
  }
  levels[2]->result.status = StepStatus::success;
  const auto recovered = solver.step(model, request);
  ASSERT_EQ(recovered.status, StepStatus::success);
  EXPECT_DOUBLE_EQ(recovered.velocity_cmd[2], .05);
  ASSERT_EQ(levels.size(), 3u);
  for(const auto* level : levels)
  {
    EXPECT_EQ(level->initializations, 1);
  }
  request.tasks = std::span(tasks).last(1);
  EXPECT_EQ(solver.step(model, request).status, StepStatus::success);
  request.dt_seconds = 0.;
  EXPECT_EQ(solver.step(model, request).status, StepStatus::invalid_input);
}

auto whole_body_backend(bool include_base = true)
{
  auto config = robot_common::load_robot_config();
  config.motion_backend = "moveit";
  config.end_effector = "gripper";
  // Reversed TCPs and interleaved base, arm, waist and head coordinates.
  KinematicsSelection selection{
    { "Mock_Base_Y",        "Joint_L_Wrist_R", "Joint_Knee",         "Joint_Head_Y",       "Joint_R_Wrist_P",
      "Joint_Hip",          "Mock_Base_Yaw",   "Joint_R_Shoulder_Y", "Joint_L_Shoulder_R", "Joint_R_Shoulder_P",
      "Joint_L_Elbow_P",    "Joint_R_Wrist_Y", "Joint_Waist",        "Joint_Head_P",       "Joint_R_Shoulder_R",
      "Joint_L_Shoulder_Y", "Joint_Ankle",     "Joint_L_Shoulder_P", "Joint_R_Elbow_P",    "Joint_L_Wrist_P",
      "Joint_L_Wrist_Y",    "Joint_R_Wrist_R", "Mock_Base_X" },
    { "Link_R_Gripper", "Link_L_Gripper" }
  };
  if(!include_base)
  {
    std::erase_if(selection.active_joints, [](const auto& name) { return name.starts_with("Mock_Base_"); });
  }
  return robot_motion_backend_factory::RobotMotionBackendFactory().load_backend(config, selection);
}

TEST(MobileManipulatorWbc, CentroidalMomentumAndBiasMatchFullBodyFiniteDifferences)
{
  auto backend = whole_body_backend();
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const CentroidalConfig config{ true, { -.2, -.2 }, { .3, .2 }, .03, .1 };
  model.configure_centroidal_dynamics(backend->description().urdf_xml, config);
  const auto n = kin.full_joint_names().size();
  const auto& ids = kin.active_indices();
  const auto [x, y, yaw] = model.base_indices();
  MobileManipulatorWbcState state{ Eigen::VectorXd::LinSpaced(n, -.1, .2), Eigen::VectorXd::Zero(n) };
  state.q_full[ids[yaw]] = .73;
  state.dq_full(ids) = Eigen::VectorXd::LinSpaced(ids.size(), -.3, .5);
  model.evaluate(state);
  const auto initial = model.centroidal_dynamics()->state();
  EXPECT_NEAR(initial.mass, 69.65387, .001);
  EXPECT_TRUE(initial.momentum.isApprox(initial.matrix * model.velocity(), 1.e-10));
  // Passive steering, wheel and mimic finger rates contribute even though they are not IK variables.
  state.dq_full = Eigen::VectorXd::LinSpaced(n, -.32, .48);
  model.evaluate(state);
  const auto measured = model.centroidal_dynamics()->state();
  const Eigen::VectorXd reference = model.q_active().array() + .04;
  model.evaluate(state, { reference.data(), ids.size() });
  EXPECT_TRUE(measured.com.isApprox(model.centroidal_dynamics()->state().com, 1.e-12));
  EXPECT_TRUE(measured.matrix.isApprox(model.centroidal_dynamics()->state().matrix, 1.e-12));

  // Hold body-frame translational rates constant while the base turns in world coordinates.
  auto sample = [&](double t) {
    MobileManipulatorWbcState shifted{ state.q_full + t * state.dq_full, state.dq_full };
    const std::array<Eigen::Index, 2> xy{ ids[x], ids[y] };
    shifted.dq_full(xy) = Eigen::Rotation2Dd(t * state.dq_full[ids[yaw]]).toRotationMatrix() * state.dq_full(xy);
    model.evaluate(shifted);
    return model.centroidal_dynamics()->state();
  };
  constexpr double h = 1.e-6;
  const auto plus = sample(h), minus = sample(-h);
  EXPECT_TRUE(((plus.com - minus.com) / (2. * h)).isApprox(measured.momentum.head<3>() / measured.mass, 1.e-7));
  EXPECT_TRUE(((plus.momentum - minus.momentum) / (2. * h)).isApprox(measured.bias, 1.e-7));
}

TEST(MobileManipulatorWbc, BothSolversLimitAccelerationUsingTheRotatedSupportRectangle)
{
  PlanarBase kin;
  MobileManipulatorWbcModel model(kin);
  const std::string urdf = R"(
    <robot name="cart">
      <link name="world"/><link name="x"/><link name="y"/>
      <link name="Link_Base"><inertial><origin xyz="0 0 1"/><mass value="10"/>
        <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
      <joint name="Mock_Base_X" type="prismatic"><parent link="world"/><child link="x"/>
        <axis xyz="1 0 0"/><limit lower="-10" upper="10" velocity="1" effort="1"/></joint>
      <joint name="Mock_Base_Y" type="prismatic"><parent link="x"/><child link="y"/>
        <axis xyz="0 1 0"/><limit lower="-10" upper="10" velocity="1" effort="1"/></joint>
      <joint name="Mock_Base_Yaw" type="continuous"><parent link="y"/><child link="Link_Base"/>
        <axis xyz="0 0 1"/></joint>
    </robot>)";
  const MobileManipulatorWbcState state{ Eigen::Vector4d(2., 0., -3., std::numbers::pi / 2.), Eigen::Vector4d::Zero() };
  const auto ones = Eigen::Vector3d::Ones();
  const JointLimits limits{ -10. * ones, 10. * ones, -ones, ones, -5. * ones, 5. * ones };
  const std::array tasks{ MobileManipulatorWbcTask{ MobileManipulatorWbcTask::BaseVelocity{ { .3, -.3, 0. } } },
                          MobileManipulatorWbcTask{ RegularizationTask{}, .001, 1 } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, tasks };
  CentroidalConfig config{ true, { -.05, -.12 }, { .16, .09 }, .01, .1 };
  for(const auto* name : { "wqp", "hqp" })
  {
    SCOPED_TRACE(name);
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", name);
    model.configure_centroidal_dynamics(urdf, config);
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success);
    // At height 1 m, ZMP = -acceleration/g. Active order is vy, wz, vx.
    EXPECT_NEAR(result.velocity_cmd[2], .04 * 9.80665 * request.dt_seconds, 2.e-5);
    EXPECT_NEAR(result.velocity_cmd[0], -.08 * 9.80665 * request.dt_seconds, 2.e-5);
    // Even maximum braking cannot put the ZMP inside this displaced support rectangle.
    auto unreachable = config;
    unreachable.support_min.x() = 1.;
    unreachable.support_max.x() = 2.;
    model.configure_centroidal_dynamics(urdf, unreachable);
    const auto failed = solver->step(model, request);
    EXPECT_EQ(failed.status, StepStatus::infeasible);
    EXPECT_EQ(failed.velocity_cmd.size(), 0);
    model.configure_centroidal_dynamics("", {});
    const auto disabled = solver->step(model, request);
    ASSERT_EQ(disabled.status, StepStatus::success);
    EXPECT_GT(disabled.velocity_cmd[2], .29);
    EXPECT_EQ(model.centroidal_dynamics(), nullptr);
  }
  config.margin = .2;
  EXPECT_THROW(model.configure_centroidal_dynamics(urdf, config), std::invalid_argument);
}

TEST(MobileManipulatorWbc, CommandReferenceUsesAcceptedJointsAndMeasuredOdometry)
{
  auto backend = whole_body_backend();
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const auto n = kin.full_joint_names().size();
  const auto& active = kin.active_indices();
  const auto limits = make_whole_body_tracking_limits(model, backend->description().urdf_xml);
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  const auto [x, y, yaw] = model.base_indices();
  state.q_full[active[yaw]] = .5;
  const auto measured = state.q_full;
  const auto initial = model.evaluate(state)[0].root_T_tcp;
  const std::array tasks{ MobileManipulatorWbcTask{ RegularizationTask{} } };
  MobileManipulatorWbcIkRequest request{ state, limits, .002, tasks };
  request.command_reference = { true, .07, .20, .05 };
  request.position_last_accepted = Eigen::VectorXd::Zero(active.size());
  request.position_last_accepted[x] = request.position_last_accepted[y] = 1.;
  request.position_last_accepted[yaw] = -1.;
  request.position_last_accepted[9] = .04;
  for(const auto* name : { "wqp", "hqp" })
  {
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", name);
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success);
    EXPECT_DOUBLE_EQ(result.q_cmd[x], 0.);
    EXPECT_DOUBLE_EQ(result.q_cmd[y], 0.);
    EXPECT_DOUBLE_EQ(result.q_cmd[yaw], .5);
    EXPECT_DOUBLE_EQ(result.q_cmd[9], .04);
    EXPECT_DOUBLE_EQ(model.q_measured()[9], 0.);
    EXPECT_TRUE(state.q_full.isApprox(measured));
    EXPECT_FALSE(model.evaluate(state, { result.q_cmd.data(), active.size() })[0].root_T_tcp.isApprox(initial));
    request.command_reference.enabled = false;
    const auto disabled = solver->step(model, request);
    ASSERT_EQ(disabled.status, StepStatus::success);
    EXPECT_DOUBLE_EQ(disabled.q_cmd[9], 0.);
    request.command_reference.enabled = true;
  }
}

TEST(MobileManipulatorWbc, CommandReferenceBrakesAtLeadLimitAndRejectsInvalidFeedback)
{
  auto config = robot_common::load_robot_config();
  config.motion_backend = "moveit";
  auto backend = robot_motion_backend_factory::RobotMotionBackendFactory().load_backend(
      config, { { "Joint_Head_P", "Joint_Waist" }, { "Link_Waist" } });
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const auto n = kin.full_joint_names().size();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  const auto unit = Eigen::Vector2d::Ones();
  const JointLimits limits{ -unit, unit, -3. * unit, 3. * unit, -50. * unit, 50. * unit };
  const std::array tasks{ MobileManipulatorWbcTask{ JointPostureTask{ Eigen::Vector2d(-1., 1.), {}, 10. } } };
  for(const auto* name : { "wqp", "hqp" })
  {
    SCOPED_TRACE(name);
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", name);
    MobileManipulatorWbcIkRequest request{ state, limits, .002, tasks };
    request.command_reference = { true, .07, .20, .05 };
    for(int cycle = 0; cycle < 80; ++cycle)
    {
      const auto result = solver->step(model, request);
      ASSERT_EQ(result.status, StepStatus::success) << cycle;
      EXPECT_LE(result.q_cmd.cwiseAbs().maxCoeff(), .07 + 1.e-10);
      if(cycle)
      {
        EXPECT_LE((result.velocity_cmd - request.velocity_last_accepted).cwiseAbs().maxCoeff(), .100001);
      }
      request.position_last_accepted = result.q_cmd;
      request.velocity_last_accepted = result.velocity_cmd;
    }
    EXPECT_TRUE(request.position_last_accepted.isApprox(Eigen::Vector2d(-.07, .07), 1.e-5));
    EXPECT_TRUE(request.velocity_last_accepted.isZero(1.e-5));
    request.position_last_accepted[0] = -.21;
    EXPECT_EQ(solver->step(model, request).status, StepStatus::infeasible);
    request.position_last_accepted[0] = -.96;
    state.q_full[kin.active_indices()[0]] = -1.01;
    EXPECT_EQ(solver->step(model, request).status, StepStatus::infeasible);
    state.q_full.setZero();
    request.position_last_accepted.resize(1);
    EXPECT_EQ(solver->step(model, request).status, StepStatus::invalid_input);
    request.position_last_accepted.resize(0);
    request.command_reference.tracking_error_stop = .07;
    EXPECT_EQ(solver->step(model, request).status, StepStatus::invalid_input);
  }
}

TEST(MobileManipulatorWbc, ManipulabilityMatchesBothArmVolumesAndFiniteDifferences)
{
  auto backend = whole_body_backend();
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const auto n = kin.full_joint_names().size();
  const auto& active = kin.active_indices();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  state.q_full[active[6]] = .7;
  state.q_full[active[8]] = -.45;
  state.q_full[active[14]] = .35;
  state.q_full[active[15]] = .3;
  state.q_full[active[7]] = -.25;
  state.q_full[active[10]] = .85;
  state.q_full[active[18]] = -.6;
  state.q_full[active[20]] = -.3;
  state.q_full[active[11]] = .4;
  const auto tasks = make_whole_body_tracking_tasks(model, {}, {}, Eigen::VectorXd::Zero(23));
  ASSERT_EQ(tasks.size(), 7u);
  std::vector<wbc_moveit::LinearizedTask> rows(tasks.size());
  wbc_moveit::linearize_tasks(model, state, tasks, rows);
  const std::array<std::vector<Eigen::Index>, 2> arms{ { { 17, 8, 15, 10, 19, 20, 1 }, { 9, 14, 7, 18, 4, 11, 21 } } };
  for(std::size_t side = 0; side < arms.size(); ++side)
  {
    SCOPED_TRACE(side);
    const auto& task = std::get<ManipulabilityTask>(tasks[5 + side].target);
    const auto& columns = arms[side];
    ASSERT_EQ(task.frame_index, 1 - side);
    ASSERT_EQ(task.joint_indices, columns);
    EXPECT_EQ(tasks[5 + side].priority, tasks[3].priority);
    const auto& row = rows[5 + side];
    EXPECT_TRUE(row.A(Eigen::all, columns).isIdentity());
    EXPECT_DOUBLE_EQ(row.A.squaredNorm(), 7.);
    const auto volume = [&]() {
      const auto& frame = model.evaluate(state)[task.frame_index];
      const Eigen::MatrixXd J = frame.jacobian(Eigen::all, columns);
      return std::sqrt((J * J.transpose()).determinant());
    };
    const double expected = volume();
    const auto metric = model.manipulability(task.frame_index, columns);
    EXPECT_NEAR(metric.value, expected, 1.e-11);
    EXPECT_GT(metric.sigma_min, 1.e-5);
    EXPECT_GT(metric.gradient.norm(), 1.e-5);
    EXPECT_TRUE(row.b.isApprox(task.gain * metric.gradient));
    constexpr double h = 1.e-5;
    for(Eigen::Index j = 0; j < 7; ++j)
    {
      auto& q = state.q_full[active[columns[j]]];
      const double nominal = q;
      q = nominal + h;
      const double plus = volume();
      q = nominal - h;
      const double minus = volume();
      q = nominal;
      EXPECT_NEAR(metric.gradient[j], (plus - minus) / (2. * h), 1.e-8) << j;
    }
    EXPECT_THROW(model.manipulability(side, columns), std::invalid_argument);
  }

  // Isolate the two gradient objectives from posture and Cartesian tracking.
  const auto limits = make_whole_body_tracking_limits(model, backend->description().urdf_xml);
  const MobileManipulatorWbcIkRequest request{ state, limits, .01, std::span(tasks).last(2) };
  for(const auto* strategy : { "wqp", "hqp" })
  {
    SCOPED_TRACE(strategy);
    auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", strategy);
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success);
    auto next = state;
    next.q_full(active) = result.q_cmd;
    for(std::size_t side = 0; side < arms.size(); ++side)
    {
      model.evaluate(state);
      const auto before = model.manipulability(1 - side, arms[side]);
      model.evaluate(next);
      EXPECT_GT(model.manipulability(1 - side, arms[side]).value, before.value);
    }
  }
}

TEST(MobileManipulatorWbc, ManipulabilityHandlesRankLossAndReusesOneEvaluation)
{
  struct Arm final : KinematicsInterface
  {
    Arm() : KinematicsInterface({ "a", "b", "c", "d", "e", "f" }, { "tool" }, {})
    {
    }
    int evaluations{};
    void compute(Eigen::Ref<const Eigen::VectorXd> q, std::span<FrameKinematics> frames) override
    {
      ++evaluations;
      auto& frame = frames.front();
      frame.root_T_tcp.setIdentity();
      frame.jacobian.setIdentity();
      frame.jacobian.col(2) = Eigen::Matrix<double, 6, 1>::Unit(0);
      frame.jacobian(2, 2) = q[0];
    }
  } arm;
  MobileManipulatorWbcModel model(arm);
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(6), Eigen::VectorXd::Zero(6) };
  ManipulabilityTask task{ 0, { 0, 1, 2, 3, 4, 5 }, .1 };
  EXPECT_THROW(model.manipulability(0, task.joint_indices), std::logic_error);
  std::array tasks{ MobileManipulatorWbcTask{ task }, MobileManipulatorWbcTask{ RegularizationTask{} } };
  std::array<wbc_moveit::LinearizedTask, 2> rows;
  wbc_moveit::linearize_tasks(model, state, tasks, rows);
  const auto singular = model.manipulability(0, task.joint_indices);
  EXPECT_EQ(arm.evaluations, 1);
  EXPECT_DOUBLE_EQ(singular.value, 0.);
  EXPECT_TRUE(singular.gradient.isZero());
  EXPECT_TRUE(rows[0].b.isZero());
  state.q_full[0] = 1.e-9;
  model.evaluate(state);
  const auto near = model.manipulability(0, task.joint_indices);
  EXPECT_NEAR(near.value, 1.e-9, 1.e-15);
  EXPECT_GT(near.sigma_min, 0.);
  EXPECT_TRUE(near.gradient.allFinite());
  EXPECT_LT(near.gradient.norm(), 10.);
  EXPECT_THROW(model.manipulability(1, task.joint_indices), std::invalid_argument);
  task.joint_indices.back() = 0;
  EXPECT_THROW(model.manipulability(0, task.joint_indices), std::invalid_argument);
  task.joint_indices.pop_back();
  EXPECT_THROW(model.manipulability(0, task.joint_indices), std::invalid_argument);
  std::get<ManipulabilityTask>(tasks[0].target).gain = -1.;
  EXPECT_THROW(wbc_moveit::linearize_tasks(model, state, tasks, rows), std::invalid_argument);
}

TEST(MobileManipulatorWbc, UpperBodyWqpFavorsArmsDuringForwardReach)
{
  auto backend = whole_body_backend(false);
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const auto limits = make_whole_body_tracking_limits(model, backend->description().urdf_xml);
  const auto n = kin.full_joint_names().size();
  const auto& ids = kin.active_indices();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  auto tasks = make_whole_body_tracking_tasks(model, {}, {}, Eigen::VectorXd::Zero(ids.size()));
  auto& waist = std::get<JointPostureTask>(tasks[2].target);
  auto& arms = std::get<JointPostureTask>(tasks[3].target);
  // Bent elbows and waist near the teleoperation start posture. Use task indices, not model column order.
  waist.q_reference << .106, -.466, 1.427, 1.151;
  arms.q_reference << -.151, -.852, .187, 1.59, -.722, .044, .355, -.361, .985, .382, -1.905, .726, -.046, -.202;
  Eigen::VectorXd initial = Eigen::VectorXd::Zero(ids.size());
  initial(waist.joint_indices) = waist.q_reference;
  initial(arms.joint_indices) = arms.q_reference;
  state.q_full(ids) = initial;
  const auto frames = model.evaluate(state);
  for(auto& task : tasks)
  {
    if(auto* tcp = std::get_if<CartesianTask>(&task.target))
    {
      tcp->target.root_T_tcp = frames[tcp->frame_index].root_T_tcp;
      tcp->target.root_T_tcp->translation().x() += .08;
    }
  }
  auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", "wqp");
  MobileManipulatorWbcIkRequest request{ state, limits, .002, tasks };
  double peak_waist = 0.;
  for(int cycle = 0; cycle < 1500; ++cycle)
  {
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success) << cycle;
    peak_waist = std::max(peak_waist, (result.q_cmd(waist.joint_indices) - waist.q_reference).norm());
    state.q_full(ids) = result.q_cmd;
    state.dq_full(ids) = result.velocity_cmd;
    request.velocity_last_accepted = result.velocity_cmd;
  }
  const auto final = model.evaluate(state);
  EXPECT_LT(peak_waist, .02);
  EXPECT_GT((model.q_active()(arms.joint_indices) - arms.q_reference).norm(), .2);
  for(const auto& task : tasks)
  {
    if(const auto* tcp = std::get_if<CartesianTask>(&task.target))
    {
      const auto& actual = final[tcp->frame_index].root_T_tcp;
      EXPECT_LT((actual.translation() - tcp->target.root_T_tcp->translation()).norm(), .01);
    }
  }
}

class WholeBodyTracking : public testing::TestWithParam<std::tuple<std::string, std::string>>
{
};

TEST_P(WholeBodyTracking, TracksBothToolsWithBaseMotionInClosedLoop)
{
  auto backend = whole_body_backend();
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  model.configure_centroidal_dynamics(backend->description().urdf_xml);
  const auto& [motion_backend, strategy] = GetParam();
  auto solver = make_mobile_manipulator_wbc_ik_solver(motion_backend, strategy);
  const auto limits = make_whole_body_tracking_limits(model, backend->description().urdf_xml);
  const auto n = kin.full_joint_names().size();
  const auto& indices = kin.active_indices();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  const auto [x, y, yaw] = model.base_indices();
  state.q_full[indices[yaw]] = .7;
  const auto initial = model.evaluate(state);
  CartesianTarget left, right;
  left.root_T_tcp = initial[1].root_T_tcp;
  right.root_T_tcp = initial[0].root_T_tcp;
  left.root_T_tcp->translation() += Eigen::Vector3d(.03, .005, .003);
  right.root_T_tcp->translation() += Eigen::Vector3d(.03, -.005, .003);
  const auto tasks = make_whole_body_tracking_tasks(model, left, right, model.q_active());
  constexpr double dt = .002;
  MobileManipulatorWbcIkRequest request{ state, limits, dt, tasks };
  for(int cycle = 0; cycle < 1000; ++cycle)
  {
    SCOPED_TRACE(cycle);
    const auto result = solver->step(model, request);
    ASSERT_EQ(result.status, StepStatus::success);
    ASSERT_EQ(result.velocity_cmd.size(), 23);
    ASSERT_EQ(result.q_cmd.size(), 23);
    const auto& last = cycle == 0 ? model.velocity() : request.velocity_last_accepted;
    const Eigen::VectorXd acceleration = (result.velocity_cmd - last) / dt;
    if(const auto* dynamics = model.centroidal_dynamics())
    {
      const auto& s = dynamics->state();
      const auto& support = dynamics->config();
      const Eigen::Vector<double, 6> rate = s.matrix * acceleration + s.bias;
      const Eigen::Vector3d force = rate.head<3>() + 9.80665 * s.mass * Eigen::Vector3d::UnitZ();
      const Eigen::Vector3d moment = rate.tail<3>() + (s.com - s.root_T_base.translation()).cross(force);
      ASSERT_GT(force.z(), 0.);
      EXPECT_GE(force.z(), 9.80665 * s.mass * support.min_normal_force_ratio - .01);
      const Eigen::Vector3d zmp =
          s.root_T_base.linear().transpose() * Eigen::Vector3d::UnitZ().cross(moment) / force.z();
      EXPECT_TRUE((zmp.head<2>().array() >= support.support_min.array() + support.margin - .001).all());
      EXPECT_TRUE((zmp.head<2>().array() <= support.support_max.array() - support.margin + .001).all());
    }
    EXPECT_TRUE((acceleration.array() <= limits.ddq_max.array() + 1.e-10).all());
    EXPECT_TRUE((acceleration.array() >= limits.ddq_min.array() - 1.e-10).all());
    EXPECT_TRUE((result.velocity_cmd.array() <= limits.dq_max.array()).all());
    EXPECT_TRUE((result.velocity_cmd.array() >= limits.dq_min.array()).all());
    EXPECT_TRUE((result.q_cmd.array() <= limits.q_max.array()).all());
    EXPECT_TRUE((result.q_cmd.array() >= limits.q_min.array()).all());
    Eigen::VectorXd rates = result.velocity_cmd;
    model.to_joint_rates(rates);
    EXPECT_TRUE(result.q_cmd.isApprox(model.q_active() + dt * rates));
    state.q_full(indices) = result.q_cmd;
    state.dq_full(indices) = rates;
    request.velocity_last_accepted = result.velocity_cmd;
  }
  const auto final = model.evaluate(state);
  const double left_error = (final[1].root_T_tcp.translation() - left.root_T_tcp->translation()).norm();
  const double right_error = (final[0].root_T_tcp.translation() - right.root_T_tcp->translation()).norm();
  const double base_displacement = std::hypot(model.q_active()[x], model.q_active()[y]);
  RecordProperty("left_error_mm", std::to_string(1000. * left_error));
  RecordProperty("right_error_mm", std::to_string(1000. * right_error));
  RecordProperty("base_displacement_mm", std::to_string(1000. * base_displacement));
  EXPECT_LT(left_error, .01);
  EXPECT_LT(right_error, .01);
  EXPECT_GT(base_displacement, .001);
}

INSTANTIATE_TEST_SUITE_P(CpuSolve, WholeBodyTracking,
                         testing::Combine(testing::Values("moveit", "curobo"), testing::Values("wqp", "hqp")),
                         [](const auto& info) { return std::get<0>(info.param) + "_" + std::get<1>(info.param); });

TEST(MobileManipulatorWbc, WholeBodyTrackingKeepsBothBaseJacobiansAndSeparatePostures)
{
  auto backend = whole_body_backend();
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const auto n = kin.full_joint_names().size();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  state.q_full[kin.active_indices()[6]] = std::numbers::pi / 2.;
  const auto frames = model.evaluate(state);
  CartesianTarget left, right;
  left.root_T_tcp = frames[1].root_T_tcp;
  right.root_T_tcp = frames[0].root_T_tcp;
  left.root_T_tcp->translation().x() += .03;
  left.feedforward_twist.x() = .02;
  right.root_T_tcp->prerotate(Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitZ()));
  right.root_T_tcp->translation() = frames[0].root_T_tcp.translation();
  const Eigen::VectorXd reference = model.q_active() + Eigen::VectorXd::LinSpaced(23, .01, .23);
  auto tasks = make_whole_body_tracking_tasks(model, left, right, reference);
  const auto limits = make_whole_body_tracking_limits(model, backend->description().urdf_xml);
  ASSERT_EQ(limits.dq_max.size(), 23);
  const auto constraints = configured_constraints();
  const auto joints = constraints["joints"];
  for(Eigen::Index i = 0; i < limits.dq_max.size(); ++i)
  {
    if(i == 0 || i == 6 || i == 22)
    {
      continue;
    }
    const auto entry = joints[model.active_joint_names()[i]];
    EXPECT_DOUBLE_EQ(limits.dq_max[i], entry["max_velocity"].as<double>());
    EXPECT_DOUBLE_EQ(limits.ddq_max[i], entry["max_acceleration"].as<double>());
    EXPECT_DOUBLE_EQ(limits.command_margin[i], entry["command_margin"].as<double>());
  }
  EXPECT_DOUBLE_EQ(limits.dq_max[0], constraints["base"]["vy"]["max_velocity"].as<double>());
  EXPECT_DOUBLE_EQ(limits.ddq_max[6], constraints["base"]["wz"]["max_acceleration"].as<double>());
  EXPECT_DOUBLE_EQ(limits.dq_max[22], constraints["base"]["vx"]["max_velocity"].as<double>());
  EXPECT_DOUBLE_EQ(limits.command_margin[6], 0.);
  EXPECT_TRUE(std::isinf(limits.q_max[6]));
  EXPECT_TRUE(limits.dq_min.isApprox(-limits.dq_max));
  EXPECT_TRUE(limits.ddq_min.isApprox(-limits.ddq_max));
  MobileManipulatorWbcVelocityConstraint bounds;
  ASSERT_EQ(wbc_moveit::linearize_constraints(model, { state, limits, .002, tasks }, bounds), StepStatus::success);
  EXPECT_EQ(bounds.matrix.rows(), 25);
  EXPECT_DOUBLE_EQ(bounds.lower[2], 0.);  // Knee starts at the lower limit.
  EXPECT_DOUBLE_EQ(bounds.upper[5], 0.);  // Hip starts at the upper limit.
  EXPECT_LT(tasks[0].priority, tasks[2].priority);
  EXPECT_LT(tasks[1].priority, tasks[3].priority);
  EXPECT_LT(tasks[2].priority, tasks[4].priority);
  EXPECT_GT(tasks[0].weight, tasks[2].weight);
  EXPECT_GT(tasks[1].weight, tasks[3].weight);
  EXPECT_GT(tasks[3].weight, tasks[4].weight);
  std::get<CartesianTask>(tasks[0].target).position_gain = 2.;
  ASSERT_TRUE(std::holds_alternative<RegularizationTask>(tasks[4].target));
  std::vector<wbc_moveit::LinearizedTask> rows(tasks.size());
  wbc_moveit::linearize_tasks(model, state, tasks, rows);
  // Compare the full 23-variable QP to all enabled costs, relative to zero velocity.
  wbc_moveit::QpProblemBuilder builder;
  builder.reset(23, 0, 25);
  builder.add_tasks(rows);
  builder.add_constraint(bounds);
  const auto& qp = builder.problem();
  ASSERT_EQ(qp.H.rows(), 23);
  EXPECT_TRUE(qp.H.isApprox(qp.H.transpose()));
  EXPECT_TRUE(qp.C.isApprox(bounds.matrix));
  EXPECT_TRUE(qp.lower.isApprox(bounds.lower));
  EXPECT_TRUE(qp.upper.isApprox(bounds.upper));
  const Eigen::VectorXd x = Eigen::VectorXd::LinSpaced(23, -.02, .03);
  double cost = 0.;
  for(const auto& row : rows)
  {
    cost += .5 * row.weight * ((row.A * x - row.b).squaredNorm() - row.b.squaredNorm());
  }
  EXPECT_NEAR(.5 * x.dot(qp.H * x) + qp.g.dot(x), cost, 1e-12);
  auto solver = wbc_moveit::make_qp_solver();
  solver->initialize(qp.g.size(), qp.A.rows(), qp.C.rows());
  const auto& result = solver->solve(qp);
  ASSERT_EQ(result.status, StepStatus::success);
  ASSERT_EQ(result.solution.size(), 23);
  const Eigen::VectorXd constrained = bounds.matrix * result.solution;
  EXPECT_LE((bounds.lower - constrained).maxCoeff(), 1.1e-5);
  EXPECT_LE((constrained - bounds.upper).maxCoeff(), 1.1e-5);
  EXPECT_LT(.5 * result.solution.dot(qp.H * result.solution) + qp.g.dot(result.solution), 0.);
  for(std::size_t i = 0; i < rows.size(); ++i)
  {
    EXPECT_EQ(rows[i].A.cols(), 23);
    EXPECT_EQ(rows[i].priority, tasks[i].priority);
    EXPECT_DOUBLE_EQ(rows[i].weight, tasks[i].weight);
  }
  EXPECT_NEAR(rows[0].b[0], .08, 1e-10);
  EXPECT_NEAR(rows[1].b[5], .1 * std::get<CartesianTask>(tasks[1].target).orientation_gain, 1e-10);
  for(std::size_t i = 0; i < 2; ++i)
  {
    EXPECT_TRUE(rows[i].A.isApprox(frames[1 - i].jacobian));
    EXPECT_NEAR(rows[i].A(1, 22), 1., 1e-10);
    EXPECT_NEAR(rows[i].A(0, 0), -1., 1e-10);
    EXPECT_NEAR(rows[i].A(5, 6), 1., 1e-10);
  }
  EXPECT_EQ(rows[2].A.rows(), 4);
  EXPECT_EQ(rows[3].A.rows(), 14);
  for(int i : { 2, 3 })
  {
    const double gain = std::get<JointPostureTask>(tasks[i].target).gain;
    EXPECT_TRUE(rows[i].b.isApprox(gain * rows[i].A * (reference - model.q_active())));
    EXPECT_TRUE((rows[i].A * rows[i].A.transpose()).isIdentity());
  }
  for(int j = 0; j < 23; ++j)
  {
    const bool waist = j == 2 || j == 5 || j == 12 || j == 16;
    const bool arm = !waist && j != 0 && j != 6 && j != 22 && j != 3 && j != 13;
    EXPECT_EQ(rows[2].A.col(j).sum(), waist ? 1. : 0.);
    EXPECT_EQ(rows[3].A.col(j).sum(), arm ? 1. : 0.);
  }
  EXPECT_TRUE(rows[4].A.isIdentity());
  EXPECT_TRUE(rows[4].b.isZero());
  EXPECT_THROW(make_whole_body_tracking_tasks(model, left, right, reference, "missing"), std::invalid_argument);
  EXPECT_THROW(make_whole_body_tracking_tasks(model, left, right, reference, "Link_R_Gripper"), std::invalid_argument);
  const auto swapped =
      make_whole_body_tracking_tasks(model, left, right, reference, "Link_R_Gripper", "Link_L_Gripper");
  EXPECT_EQ(std::get<CartesianTask>(swapped[0].target).frame_index, 0u);
  EXPECT_EQ(std::get<CartesianTask>(swapped[1].target).frame_index, 1u);
  EXPECT_NO_THROW(wbc_moveit::linearize_tasks(model, state, swapped, rows));
  auto& posture = std::get<JointPostureTask>(tasks[2].target);
  posture.joint_indices[0] = posture.joint_indices[1];
  EXPECT_THROW(wbc_moveit::linearize_tasks(model, state, tasks, rows), std::invalid_argument);
}

TEST(MobileManipulatorWbc, JointMarginsAllowHoldingAndRetreatButNeverMotionDeeperIntoTheReserve)
{
  auto config = robot_common::load_robot_config();
  config.motion_backend = "moveit";
  auto backend = robot_motion_backend_factory::RobotMotionBackendFactory().load_backend(
      config, { { "Joint_Head_P", "Joint_Waist" }, { "Link_Waist" } });
  auto& kin = backend->kinematics();
  MobileManipulatorWbcModel model(kin);
  const std::string urdf = R"(
    <robot name="bounded">
      <link name="base"/><link name="waist"/><link name="head"/>
      <joint name="Joint_Waist" type="revolute">
        <parent link="base"/><child link="waist"/>
        <limit lower="-1" upper="1" effort="1" velocity="0.25"/>
      </joint>
      <joint name="Joint_Head_P" type="revolute">
        <parent link="waist"/><child link="head"/>
        <limit lower="-1" upper="1" effort="1" velocity="0"/>
      </joint>
    </robot>)";
  auto limits = make_whole_body_tracking_limits(model, urdf);
  const auto joints = configured_constraints()["joints"];
  EXPECT_DOUBLE_EQ(limits.dq_max[1], std::min(.25, joints["Joint_Waist"]["max_velocity"].as<double>()));
  EXPECT_DOUBLE_EQ(limits.dq_max[0], joints["Joint_Head_P"]["max_velocity"].as<double>());
  // Keep the numerical example independent of the robot's tunable preset.
  limits.command_margin = Eigen::Vector2d(.03, .04);
  limits.dq_max = Eigen::Vector2d(2., 1.);
  limits.dq_min = -limits.dq_max;
  limits.ddq_max = Eigen::Vector2d(5., 3.);
  limits.ddq_min = -limits.ddq_max;
  const auto n = kin.full_joint_names().size();
  MobileManipulatorWbcState state{ Eigen::VectorXd::Zero(n), Eigen::VectorXd::Zero(n) };
  const auto& indices = kin.active_indices();
  state.q_full[indices[0]] = limits.q_min[0] + .01;
  state.q_full[indices[1]] = limits.q_max[1] - .01;
  model.evaluate(state);
  MobileManipulatorWbcIkRequest request{ state, limits, .01, {} };
  MobileManipulatorWbcVelocityConstraint out;
  ASSERT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::success);
  EXPECT_TRUE(out.matrix.isIdentity());
  EXPECT_DOUBLE_EQ(out.lower[0], 0.);
  EXPECT_GT(out.upper[0], 0.);
  EXPECT_DOUBLE_EQ(out.upper[1], 0.);
  EXPECT_LT(out.lower[1], 0.);

  // A fixed-base WQP must not drive either joint farther into its reserve.
  auto solver = make_mobile_manipulator_wbc_ik_solver("moveit", "wqp");
  const std::array tasks{ MobileManipulatorWbcTask{ JointPostureTask{ Eigen::Vector2d(-1., 1.) } } };
  request.tasks = tasks;
  const auto held = solver->step(model, request);
  ASSERT_EQ(held.status, StepStatus::success);
  EXPECT_GE(held.q_cmd[0], model.q_active()[0]);
  EXPECT_LE(held.q_cmd[1], model.q_active()[1]);

  // The previous accepted speed cannot be stopped within this cycle.
  request.velocity_last_accepted = Eigen::Vector2d(0., .5);
  EXPECT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::infeasible);
  EXPECT_EQ(solver->step(model, request).status, StepStatus::infeasible);
  request.velocity_last_accepted.setZero();
  state.q_full[indices[0]] = limits.q_min[0] + limits.command_margin[0] + .0001;
  state.q_full[indices[1]] = limits.q_max[1] - limits.command_margin[1] - .0002;
  model.evaluate(state);
  ASSERT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::success);
  // Leave stopping distance after the next position command, in both directions.
  EXPECT_LT(out.lower[0], 0.);
  EXPECT_GT(out.upper[1], 0.);
  EXPECT_NEAR(-out.lower[0] * request.dt_seconds + std::pow(out.lower[0], 2) / 10., .0001, 1e-12);
  EXPECT_NEAR(out.upper[1] * request.dt_seconds + std::pow(out.upper[1], 2) / 6., .0002, 1e-12);

  // Approach both margins at the fastest admissible rate with a jittering period.
  // A one-step position clamp alone eventually conflicts with the acceleration cap.
  state.q_full[indices[0]] = -.9;
  state.q_full[indices[1]] = .9;
  limits.ddq_min = Eigen::Vector2d(-3., -2.);
  request.velocity_last_accepted = Eigen::Vector2d(-.6, .4);
  for(int cycle = 0; cycle < 250; ++cycle)
  {
    request.dt_seconds = cycle % 2 == 0 ? .0018 : .0022;
    model.evaluate(state);
    ASSERT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::success) << cycle;
    const Eigen::Vector2d next(out.lower[0], out.upper[1]);
    const Eigen::Vector2d acceleration = (next - request.velocity_last_accepted) / request.dt_seconds;
    EXPECT_TRUE((acceleration.array() >= limits.ddq_min.array() - 1.e-10).all());
    EXPECT_TRUE((acceleration.array() <= limits.ddq_max.array() + 1.e-10).all());
    state.q_full(indices) += request.dt_seconds * next;
    EXPECT_GE(state.q_full[indices[0]], -.97 - 1.e-12);
    EXPECT_LE(state.q_full[indices[1]], .96 + 1.e-12);
    request.velocity_last_accepted = next;
  }
  EXPECT_NEAR(state.q_full[indices[0]], -.97, 1.e-10);
  EXPECT_NEAR(state.q_full[indices[1]], .96, 1.e-10);
  EXPECT_TRUE(request.velocity_last_accepted.isZero(1.e-8));
  limits.command_margin[1] = (limits.q_max[1] - limits.q_min[1]) / 2.;
  EXPECT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::invalid_input);
}

TEST(MobileManipulatorWbc, BodyAccelerationUsesMeasuredThenAcceptedVelocityAndWorldPositionBoundsRotate)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  const auto description = robot_motion_backend_factory::load_description(robot_common::load_robot_config());
  auto limits = make_whole_body_tracking_limits(model, description.urdf_xml);
  // Active order is vy, wz, vx. At 90 degrees world +y is body +x.
  limits.dq_max = Eigen::Vector3d(.2, .5, .3);
  limits.dq_min = -limits.dq_max;
  limits.ddq_max = Eigen::Vector3d(.4, 1., .5);
  limits.ddq_min = -limits.ddq_max;
  limits.q_max[2] = 1.01;
  const MobileManipulatorWbcState state{ Eigen::Vector4d(1., 0., 2., std::numbers::pi / 2.),
                                         Eigen::Vector4d(0., 0., .28, 0.) };
  model.evaluate(state);
  std::array extra{ MobileManipulatorWbcVelocityConstraint{
      Eigen::RowVector3d(1., 0., 1.), Eigen::VectorXd::Constant(1, -.2), Eigen::VectorXd::Constant(1, .2) } };
  MobileManipulatorWbcIkRequest request{ state, limits, .1, {}, extra };
  MobileManipulatorWbcVelocityConstraint out;
  ASSERT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::success);
  ASSERT_EQ(out.matrix.rows(), 6);
  EXPECT_TRUE(out.matrix.topRows(3).isIdentity());
  EXPECT_NEAR(out.lower[2], .23, 1e-12);
  EXPECT_NEAR(out.upper[2], .3, 1e-12);
  EXPECT_NEAR(out.upper[1], .1, 1e-12);
  EXPECT_NEAR(out.matrix(3, 0), -1., 1e-12);
  EXPECT_NEAR(out.matrix(4, 2), 1., 1e-12);
  EXPECT_NEAR(out.upper[3], .1, 1e-12);
  EXPECT_TRUE(out.matrix.row(5).isApprox(extra[0].matrix));
  EXPECT_DOUBLE_EQ(out.lower[5], -.2);
  request.velocity_last_accepted = Eigen::Vector3d(0., -.2, 0.);
  ASSERT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::success);
  EXPECT_NEAR(out.lower[2], -.05, 1e-12);
  EXPECT_NEAR(out.upper[1], -.1, 1e-12);
  request.dt_seconds = 0.;
  EXPECT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::invalid_input);
  request.dt_seconds = .1;
  extra[0].matrix.resize(1, 2);
  EXPECT_EQ(wbc_moveit::linearize_constraints(model, request, out), StepStatus::invalid_input);
}

TEST(MobileManipulatorWbc, InvalidFrameAndNonFiniteTwistAreRejected)
{
  PlanarBase backend;
  MobileManipulatorWbcModel model(backend);
  MobileManipulatorWbcState state{ Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero() };
  std::array tasks{ MobileManipulatorWbcTask{ CartesianTask{ 1, {} } } };
  std::array<wbc_moveit::LinearizedTask, 1> rows;
  EXPECT_THROW(wbc_moveit::linearize_tasks(model, state, tasks, rows), std::invalid_argument);
  auto& tcp = std::get<CartesianTask>(tasks[0].target);
  tcp.frame_index = 0;
  tcp.target.feedforward_twist[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(wbc_moveit::linearize_tasks(model, state, tasks, rows), std::invalid_argument);
}

TEST(MobileManipulatorWbc, RequestKeepsWeightedTasksAndHardBoundsSeparate)
{
  using Task = MobileManipulatorWbcTask;
  const std::array tasks{ Task{ Task::Cartesian{ 0, CartesianTarget{} }, 2., 0 },
                          Task{ Task::Posture{ Eigen::Vector3d::Zero() }, 1., 1 },
                          Task{ Task::BaseVelocity{ Eigen::Vector3d(.2, 0., 0.) }, 3., 0 } };
  const std::array bounds{ MobileManipulatorWbcVelocityConstraint{
      Eigen::Matrix3d::Identity(), -Eigen::Vector3d::Ones(), Eigen::Vector3d::Ones() } };
  const MobileManipulatorWbcState state{};
  const JointLimits limits{};
  const MobileManipulatorWbcIkRequest request{ state, limits, .002, tasks, bounds };
  EXPECT_EQ(request.tasks.size(), 3u);
  EXPECT_EQ(request.tasks[0].priority, request.tasks[2].priority);
  EXPECT_LT(request.tasks[0].priority, request.tasks[1].priority);
  EXPECT_DOUBLE_EQ(request.tasks[2].weight, 3.);
  EXPECT_EQ(request.constraints.size(), 1u);
  EXPECT_EQ(MobileManipulatorWbcIkResult{}.status, StepStatus::invalid_input);
}
}  // namespace
