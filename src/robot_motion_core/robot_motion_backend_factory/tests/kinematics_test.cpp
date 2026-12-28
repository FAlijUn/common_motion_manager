#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <robot_motion_backend_factory/moveit/motion_backend.hpp>

#include <cuda_runtime_api.h>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
using robot_motion_backend_factory::RobotMotionBackendFactory;
using robot_kinematics_interface::KinematicsSelection;

KinematicsSelection arm_selection(const std::string& tcp)
{
  KinematicsSelection selection;
  for(const std::string side : {"R", "L"})
  {
    selection.tool_frames.push_back("Link_" + side + "_" + tcp);
    for(const std::string joint : {"Wrist_R", "Wrist_P", "Wrist_Y", "Elbow_P", "Shoulder_Y", "Shoulder_R", "Shoulder_P"})
    {
      selection.active_joints.push_back("Joint_" + side + "_" + joint);
    }
  }
  return selection;
}

// Compare d(position)/dq and the root-frame angular velocity of each TCP.
void finite_difference(robot_kinematics_interface::KinematicsInterface& kinematics, const KinematicsSelection& selection,
                       const Eigen::VectorXd& q, double h, double tolerance)
{
  ASSERT_EQ(kinematics.active_joint_names(), selection.active_joints);
  ASSERT_EQ(kinematics.tool_frames(), selection.tool_frames);
  const auto frames = kinematics.evaluate(q);
  std::vector<robot_kinematics_interface::FrameKinematics> reference(frames.begin(), frames.end());
  for(std::size_t col = 0; col < selection.active_joints.size(); ++col)
  {
    const auto& names = kinematics.full_joint_names();
    const auto joint = std::find(names.begin(), names.end(), selection.active_joints[col]);
    ASSERT_NE(joint, names.end());
    auto perturbed = q;
    perturbed[joint - names.begin()] += h;
    std::vector<Eigen::Isometry3d> plus;
    for(const auto& frame : kinematics.evaluate(perturbed))
    {
      plus.push_back(frame.root_T_tcp);
    }
    perturbed[joint - names.begin()] -= 2 * h;
    const auto minus = kinematics.evaluate(perturbed);
    for(std::size_t i = 0; i < reference.size(); ++i)
    {
      SCOPED_TRACE(selection.tool_frames[i] + " / " + selection.active_joints[col]);
      const Eigen::Vector3d linear = (plus[i].translation() - minus[i].root_T_tcp.translation()) / (2 * h);
      const Eigen::AngleAxisd delta(plus[i].linear() * minus[i].root_T_tcp.linear().transpose());
      const Eigen::Vector3d angular = delta.axis() * (delta.angle() / (2 * h));
      const auto expected = reference[i].jacobian.col(col);
      EXPECT_LT((expected.head<3>() - linear).norm(), tolerance);
      EXPECT_LT((expected.tail<3>() - angular).norm(), tolerance);
    }
  }
}

TEST(DifferentialKinematics, MoveItWristAndGripperJacobians)
{
  const RobotMotionBackendFactory factory;
  auto config = robot_common::load_robot_config();
  config.motion_backend = "moveit";
  for(const std::string tool : {"none", "gripper"})
  {
    config.end_effector = tool;
    const auto selection = arm_selection(tool == "gripper" ? "Gripper" : "Wrist_R");
    auto backend = factory.load_backend(config, selection);
    auto& kin = backend->kinematics();
    const auto dof = kin.full_joint_names().size();
    ASSERT_EQ(dof, tool == "gripper" ? 33u : 31u);
    const Eigen::VectorXd q = Eigen::VectorXd::LinSpaced(dof, -0.25, 0.31);
    finite_difference(kin, selection, q, 1e-6, 1e-7);
    EXPECT_THROW(kin.evaluate(Eigen::VectorXd::Zero(14)), std::invalid_argument);
    EXPECT_THROW(kin.evaluate(Eigen::VectorXd::Constant(dof, std::numeric_limits<double>::quiet_NaN())),
                 std::invalid_argument);
  }
}

TEST(DifferentialKinematics, CpuWorkspaceRetainsGripperModelWithoutLoadingCuda)
{
  auto config = robot_common::load_robot_config();
  config.motion_backend = "curobo";
  config.end_effector = "gripper";
  const auto selection = arm_selection("Gripper");
  auto kin = robot_motion_backend_factory::make_cpu_kinematics(
      robot_motion_backend_factory::load_description(config), selection);
  const auto q = Eigen::VectorXd::LinSpaced(kin->full_joint_names().size(), -.25, .31);
  finite_difference(*kin, selection, q, 1e-6, 1e-7);
}

TEST(DifferentialKinematics, SrdfArmChainsAndAdditionalWaistColumn)
{
  auto config = robot_common::load_robot_config();
  config.end_effector = "gripper";
  auto description = robot_motion_backend_factory::load_description(config);
  description.srdf_xml = R"(<robot name="H01_E1.2_withshell">
    <group name="left_arm"><chain base_link="Link_Waist" tip_link="Link_L_Wrist_R"/></group>
    <group name="right_arm"><chain base_link="Link_Waist" tip_link="Link_R_Wrist_R"/></group>
    <group name="both"><group name="left_arm"/><group name="right_arm"/></group>
  </robot>)";
  auto selection = arm_selection("Gripper");
  for(bool include_waist : {false, true})
  {
    if(include_waist)
    {
      selection.active_joints.push_back("Joint_Waist");
    }
    robot_motion_backend_factory::MoveItMotionBackend backend(description, selection);
    const auto& native = backend.robot_model().native_model();
    ASSERT_TRUE(native.hasJointModelGroup("left_arm"));
    ASSERT_TRUE(native.hasJointModelGroup("right_arm"));
    auto& kin = backend.kinematics();
    const Eigen::VectorXd q = Eigen::VectorXd::LinSpaced(kin.full_joint_names().size(), -0.21, 0.33);
    finite_difference(kin, selection, q, 1e-6, 1e-7);
  }
}

TEST(DifferentialKinematics, MoveItProjectsCrossBranchMimicsAndHandlesRigidFrames)
{
  robot_model_interface::RobotDescription description{{}, R"(
    <robot name="coupled">
      <link name="base"/><link name="actuator"/><link name="mount"/><link name="finger"/><link name="tip"/>
      <joint name="drive" type="prismatic">
        <parent link="base"/><child link="actuator"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="1" velocity="1"/>
      </joint>
      <joint name="mount_joint" type="fixed"><parent link="base"/><child link="mount"/>
        <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/>
      </joint>
      <joint name="follower" type="prismatic">
        <parent link="mount"/><child link="finger"/><axis xyz="1 0 0"/>
        <mimic joint="drive" multiplier="-2" offset="0.1"/>
        <limit lower="-3" upper="3" effort="1" velocity="1"/>
      </joint>
      <joint name="follower2" type="prismatic">
        <parent link="finger"/><child link="tip"/><axis xyz="1 0 0"/>
        <mimic joint="drive" multiplier="0.5" offset="0"/>
        <limit lower="-1" upper="1" effort="1" velocity="1"/>
      </joint>
    </robot>)", "coupled"};
  const KinematicsSelection selection{{"drive"}, {"tip", "mount", "base", "actuator"}};
  robot_motion_backend_factory::MoveItMotionBackend backend(std::move(description), selection);
  auto& kin = backend.kinematics();
  const Eigen::VectorXd q = Eigen::VectorXd::Constant(1, 0.3);
  const auto result = kin.evaluate(q);
  EXPECT_NEAR(result[0].root_T_tcp.translation().y(), -0.35, 1e-12);
  EXPECT_NEAR(result[0].jacobian(1, 0), -1.5, 1e-12);
  EXPECT_TRUE(result[1].jacobian.isZero());
  EXPECT_TRUE(result[2].root_T_tcp.matrix().isIdentity());
  EXPECT_TRUE(result[2].jacobian.isZero());
  EXPECT_NEAR(result[3].jacobian(0, 0), 1., 1e-12);
  finite_difference(kin, selection, q, 1e-6, 1e-8);
}

TEST(DifferentialKinematics, CuRoboMatchesMoveItInActiveColumnAndTcpOrder)
{
  const RobotMotionBackendFactory factory;
  int count = 0;
  const auto status = cudaGetDeviceCount(&count);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && count == 0))
  {
    GTEST_SKIP();
  }
  ASSERT_EQ(status, cudaSuccess);
  auto config = robot_common::load_robot_config();
  config.end_effector = "gripper";
  // Mix a non-leaf wrist with a gripper to exercise explicit cuRobo frame binding.
  auto selection = arm_selection("Gripper");
  selection.tool_frames.front() = "Link_R_Wrist_R";
  config.motion_backend = "moveit";
  auto cpu = factory.load_backend(config, selection);
  config.motion_backend = "curobo";
  auto gpu = factory.load_backend(config, selection);
  auto& kin = gpu->kinematics();
  ASSERT_EQ(cpu->kinematics().full_joint_names(), kin.full_joint_names());
  const Eigen::VectorXd q = Eigen::VectorXd::LinSpaced(kin.full_joint_names().size(), -0.25, 0.31);
  finite_difference(kin, selection, q, 1e-3, 5e-4);
  // Bind a task-specific non-leaf reference on the already running backend.
  KinematicsSelection task_selection{selection.active_joints, {"Link_Waist", "Link_L_Wrist_R"}};
  auto task_gpu = gpu->create_kinematics(task_selection);
  auto task_cpu = cpu->create_kinematics(task_selection);
  auto task_frames = task_gpu->evaluate(q);
  const auto task_expected = task_cpu->evaluate(q);
  ASSERT_EQ(task_frames.size(), task_expected.size());
  for(size_t i = 0; i < task_frames.size(); ++i)
  {
    EXPECT_LT((task_frames[i].root_T_tcp.matrix() - task_expected[i].root_T_tcp.matrix()).norm(), 1e-5);
    EXPECT_LT((task_frames[i].jacobian - task_expected[i].jacobian).norm(), 1e-5);
  }
  const auto actual = kin.evaluate(q);
  const auto expected = cpu->kinematics().evaluate(q);
  ASSERT_EQ(actual.size(), expected.size());
  for(std::size_t i = 0; i < actual.size(); ++i)
  {
    EXPECT_LT((actual[i].root_T_tcp.matrix() - expected[i].root_T_tcp.matrix()).norm(), 1e-5);
    EXPECT_LT((actual[i].jacobian - expected[i].jacobian).norm(), 1e-5);
  }
}
}  // namespace
