#include <robot_meta_task/home.hpp>
#include <robot_meta_task/task_resources.hpp>
#include <yaml-cpp/yaml.h>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <robot_controllers/joint_controller/joint_command_controller.hpp>
#include <robot_motion_mujoco/mujoco_model.hpp>
#include <robot_mujoco_hardware/mujoco_description.hpp>

#include <cmath>
#include <fstream>
#include <sstream>

namespace
{
const auto period = std::chrono::milliseconds(2);
const rclcpp::Duration step(period);
const rclcpp::Time start(0, 0, RCL_ROS_TIME);

class Home : public testing::Test
{
protected:
  const std::filesystem::path path = std::filesystem::path(testing::TempDir()) / "g1_home_test.yaml";

  void TearDown() override
  {
    std::filesystem::remove(path);
  }

  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

std::size_t joint_count(const robot_meta_task::HomePose& pose)
{
  std::size_t count = 0;
  for(const auto& [name, group] : pose.groups)
  {
    count += group.joints.size();
  }
  return count;
}

class Rig
{
public:
  explicit Rig(const std::string& tool)
    : model(robot_model_interface::RobotModelFactory::create(
          { "curobo", "unitree_g1", tool, robot_config::BaseType::kFixed }))
    , hardware(robot_motion_hardware::mujoco_hardware_description(*model), true, true)
    , pose(robot_meta_task::load_home_pose(model->urdf_model()))
  {
  }

  void activate()
  {
    for(const auto& [group_name, group] : pose.groups)
    {
      const auto& name = group.controller;
      auto& controller = *controllers.emplace_back(std::make_unique<robot_controllers::JointCommandController>());
      rclcpp::NodeOptions options;
      options.start_parameter_services(false).start_parameter_event_publisher(false);
      ASSERT_EQ(controller.init(name, "", options), controller_interface::return_type::OK);
      ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      ASSERT_TRUE(controller.set_chained_mode(true));
      auto refs = controller.export_reference_interfaces();
      hardware.import_controller_reference_interfaces(name, refs);
      std::vector<hardware_interface::LoanedCommandInterface> commands;
      for(const auto& key : controller.command_interface_configuration().names)
      {
        commands.push_back(hardware.claim_command_interface(key));
      }
      std::vector<hardware_interface::LoanedStateInterface> states;
      for(const auto& key : controller.state_interface_configuration().names)
      {
        states.push_back(hardware.claim_state_interface(key));
      }
      controller.assign_interfaces(std::move(commands), std::move(states));
      ASSERT_EQ(controller.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      hardware.make_controller_reference_interfaces_available(name);
    }
    ASSERT_TRUE(hardware.read(time, step).ok);
  }

  void advance()
  {
    for(auto& controller : controllers)
    {
      ASSERT_EQ(controller->update(time, step), controller_interface::return_type::OK);
    }
    ASSERT_TRUE(hardware.write(time, step).ok);
    time += step;
    ASSERT_TRUE(hardware.read(time, step).ok);
  }

  std::string deviations()
  {
    std::ostringstream report;
    for(const auto& [name, group] : pose.groups)
    {
      for(const auto& target : group.joints)
      {
        const double error = hardware.claim_state_interface(target.joint + "/position").get_value() - target.position;
        const double velocity = hardware.claim_state_interface(target.joint + "/velocity").get_value();
        if(std::abs(error) > pose.position_tolerance || std::abs(velocity) > pose.velocity_tolerance)
        {
          report << target.joint << " error=" << error << " dq=" << velocity << "\n";
        }
      }
    }
    return report.str();
  }

  std::unique_ptr<robot_model_interface::RobotModelInterface> model;
  hardware_interface::ResourceManager hardware;
  robot_meta_task::HomePose pose;
  std::vector<std::unique_ptr<robot_controllers::JointCommandController>> controllers;
  rclcpp::Time time{ start };
};

TEST_F(Home, SelectsPoseByBodyWithoutFallingBackToG1)
{
  const auto g1 = robot_meta_task::home_pose_path("unitree_g1");
  const auto other = robot_meta_task::home_pose_path("test_body");
  EXPECT_EQ(other, g1.parent_path().parent_path() / "test_body/home.yaml");
  EXPECT_THROW(robot_meta_task::home_pose_path("../unitree_g1"), std::invalid_argument);
  EXPECT_THROW(robot_meta_task::home_pose_path(""), std::invalid_argument);

  Rig rig("none");
  EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), other), std::invalid_argument);
  EXPECT_EQ(joint_count(robot_meta_task::load_home_pose(rig.model->urdf_model(), g1)), 29u);
}

TEST_F(Home, NominalPoseHasNoSelfCollision)
{
  for(const std::string tool : { "none", "unitree_g1_rubber", "unitree_g1" })
  {
    SCOPED_TRACE(tool);
    const auto robot = robot_model_interface::RobotModelFactory::create(
        { "curobo", "unitree_g1", tool, robot_config::BaseType::kFixed });
    robot_motion_mujoco::MujocoModel scene(robot->world_description());
    const auto& model = scene.model();
    auto& data = scene.data();
    const auto pose = robot_meta_task::load_home_pose(robot->urdf_model());
    for(const auto& [name, group] : pose.groups)
    {
      for(const auto& target : group.joints)
      {
        const int id = mj_name2id(&model, mjOBJ_JOINT, target.joint.c_str());
        ASSERT_GE(id, 0) << target.joint;
        data.qpos[model.jnt_qposadr[id]] = target.position;
      }
    }
    mj_forward(&model, &data);
    for(int i = 0; i < data.ncon; ++i)
    {
      const auto& contact = data.contact[i];
      const int first = model.geom_bodyid[contact.geom[0]];
      const int second = model.geom_bodyid[contact.geom[1]];
      if(first == 0 || second == 0)
      {
        continue;  // Ground contact is allowed.
      }
      EXPECT_GE(contact.dist, 0.0) << mj_id2name(&model, mjOBJ_BODY, first) << " / "
                                   << mj_id2name(&model, mjOBJ_BODY, second);
    }
  }
}

TEST_F(Home, ReachesAndHandsOffSupportedPoseWithEachTool)
{
  for(const std::string tool : { "none", "unitree_g1_rubber", "unitree_g1" })
  {
    SCOPED_TRACE(tool);
    Rig rig(tool);
    ASSERT_EQ(joint_count(rig.pose), tool == "unitree_g1" ? 43u : 29u);
    ASSERT_NO_FATAL_FAILURE(rig.activate());
    auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model());
    EXPECT_EQ(home->status(), robot_meta_task::TaskStatus::kReady);
    while(rig.time.nanoseconds() <= rig.pose.timeout.count())
    {
      const auto status = home->tick(period);
      if(status != robot_meta_task::TaskStatus::kRunning)
      {
        break;
      }
      ASSERT_NO_FATAL_FAILURE(rig.advance());
    }
    EXPECT_EQ(home->status(), robot_meta_task::TaskStatus::kSucceeded) << home->error() << "\n" << rig.deviations();
    if(home->status() != robot_meta_task::TaskStatus::kSucceeded)
    {
      continue;
    }
    EXPECT_GE(rig.time.nanoseconds(), rig.pose.settle_time.count());
    ASSERT_NO_FATAL_FAILURE(rig.advance());
    EXPECT_EQ(rig.deviations(), "");
    home.reset();
    EXPECT_FALSE(rig.hardware.command_interface_is_claimed("left_arm_controller/left_elbow_joint/position"));

    // A separate owner can now claim all groups and refresh the pose.
    robot_meta_task::TaskResources next;
    for(const auto& [name, group] : rig.pose.groups)
    {
      next.joint_motion.try_emplace(name, rig.hardware, group);
    }
    for(int i = 0; i < 200; ++i)
    {
      for(const auto& [name, group] : rig.pose.groups)
      {
        next.joint_motion.at(name).command(group.joints);
      }
      ASSERT_NO_FATAL_FAILURE(rig.advance());
    }
    EXPECT_EQ(rig.deviations(), "");
  }
}

TEST_F(Home, LowerSettlesFirstAndIsRefreshedUntilUpperIsCanceled)
{
  Rig rig("none");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model());
  std::map<std::string, hardware_interface::CommandInterface> refs;
  for(auto& controller : rig.controllers)
  {
    for(auto& ref : controller->export_reference_interfaces())
    {
      const auto name = ref.get_name();
      refs.emplace(name, std::move(ref));
    }
  }
  const auto& knee = refs.at("left_leg_controller/left_knee_joint/position");
  const auto& elbow = refs.at("left_arm_controller/left_elbow_joint/position");
  const auto initial = rig.hardware.claim_state_interface("left_elbow_joint/position").get_value();
  const auto& leg = rig.pose.groups.at("left_leg");
  const auto& arm = rig.pose.groups.at("left_arm");
  const auto target = [](const auto& group, const std::string& joint) {
    for(const auto& value : group.joints)
    {
      if(value.joint == joint)
      {
        return value.position;
      }
    }
    throw std::logic_error("Missing test joint");
  };
  const auto knee_goal = target(leg, "left_knee_joint");
  const auto elbow_goal = target(arm, "left_elbow_joint");
  ASSERT_NE(initial, elbow_goal);
  int upper_ticks = 0;
  while(upper_ticks < 60)
  {
    ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning) << home->error();
    EXPECT_DOUBLE_EQ(knee.get_value(), knee_goal);
    if(elbow.get_value() == elbow_goal)
    {
      EXPECT_GE(rig.time.nanoseconds(), rig.pose.settle_time.count());
      ++upper_ticks;
    }
    else
    {
      EXPECT_EQ(upper_ticks, 0);
      EXPECT_DOUBLE_EQ(elbow.get_value(), initial);
    }
    ASSERT_NO_FATAL_FAILURE(rig.advance());
    ASSERT_LT(rig.time.nanoseconds(), rig.pose.timeout.count());
  }
  home->cancel();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  EXPECT_DOUBLE_EQ(refs.at("left_leg_controller/left_knee_joint/kp").get_value(), 0);
  EXPECT_DOUBLE_EQ(refs.at("left_arm_controller/left_elbow_joint/kp").get_value(), 0);
}

TEST_F(Home, StandaloneSubtreesOnlyClaimTheirOwnGroups)
{
  Rig rig("unitree_g1");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  for(const bool lower : { true, false })
  {
    const auto tree = lower ? "lower_body_home.xml" : "upper_body_home.xml";
    auto task = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model(), {}, tree);
    for(const auto& [name, group] : rig.pose.groups)
    {
      const bool is_lower = name == "left_leg" || name == "right_leg" || name == "waist";
      const auto key = group.controller + "/" + group.joints.front().joint + "/position";
      EXPECT_EQ(rig.hardware.command_interface_is_claimed(key), lower == is_lower) << name;
    }
    ASSERT_EQ(task->tick(period), robot_meta_task::TaskStatus::kRunning);
    task->cancel();
    ASSERT_EQ(task->tick(period), robot_meta_task::TaskStatus::kCanceled);
  }
}

TEST_F(Home, CompletedTaskDoesNotRefreshControllerWatchdog)
{
  Rig rig("none");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model());
  while(home->tick(period) == robot_meta_task::TaskStatus::kRunning)
  {
    ASSERT_NO_FATAL_FAILURE(rig.advance());
    ASSERT_LE(rig.time.nanoseconds(), rig.pose.timeout.count());
  }
  ASSERT_EQ(home->status(), robot_meta_task::TaskStatus::kSucceeded);
  ASSERT_NO_FATAL_FAILURE(rig.advance());
  auto effort = rig.hardware.claim_state_interface("left_elbow_joint/effort");
  ASSERT_NE(effort.get_value(), 0.0);
  for(int i = 0; i < 100; ++i)
  {
    ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kSucceeded);
    ASSERT_NO_FATAL_FAILURE(rig.advance());
  }
  EXPECT_DOUBLE_EQ(effort.get_value(), 0.0);
}

TEST_F(Home, CancelClearsFrameAndReleasesOnDestruction)
{
  Rig rig("none");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  const std::string key = "left_leg_controller/left_knee_joint/position";
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model());
  ASSERT_TRUE(rig.hardware.command_interface_is_claimed(key));
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  home->cancel();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  ASSERT_NO_FATAL_FAILURE(rig.advance());
  EXPECT_DOUBLE_EQ(rig.hardware.claim_state_interface("left_knee_joint/effort").get_value(), 0.0);
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  home.reset();
  EXPECT_FALSE(rig.hardware.command_interface_is_claimed(key));
}

TEST_F(Home, TimeoutUsesControlTimeAndDoesNotReportSuccess)
{
  Rig rig("none");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model());
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_EQ(home->tick(rig.pose.timeout), robot_meta_task::TaskStatus::kFailed);
  EXPECT_NE(home->error().find("timed out"), std::string::npos);
  ASSERT_NO_FATAL_FAILURE(rig.advance());
  EXPECT_DOUBLE_EQ(rig.hardware.claim_state_interface("left_knee_joint/effort").get_value(), 0.0);
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kFailed);
}

TEST_F(Home, RejectsMissingOrClaimedReferencesWithoutLeakingEarlierClaims)
{
  Rig rig("none");
  EXPECT_THROW(robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model()), std::runtime_error);
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto taken = rig.hardware.claim_command_interface("right_arm_controller/right_elbow_joint/kp");
  EXPECT_THROW(robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model()), std::runtime_error);
  EXPECT_FALSE(rig.hardware.command_interface_is_claimed("left_leg_controller/left_knee_joint/kp"));
}

TEST_F(Home, ReachesArmPoseWithIndependentWaistSupport)
{
  Rig rig("none");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["groups"] = YAML::Load("[left_arm, right_arm]");
  // Older custom poses select groups without defining stages.
  yaml["home"].remove("stages");
  std::ofstream(path) << yaml;
  // The pelvis is fixed, but the torso still needs support under gravity.
  const auto waist = rig.pose.groups.at("waist");
  rig.pose = robot_meta_task::load_home_pose(rig.model->urdf_model(), path);
  rig.pose.groups.emplace("waist", waist);
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  robot_meta_task::JointMotion support(rig.hardware, waist);
  ASSERT_EQ(rig.controllers.size(), 3u);
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model(), path);
  while(home->tick(period) == robot_meta_task::TaskStatus::kRunning)
  {
    support.command(waist.joints);
    ASSERT_NO_FATAL_FAILURE(rig.advance());
    ASSERT_LE(rig.time.nanoseconds(), rig.pose.timeout.count());
  }
  EXPECT_EQ(home->status(), robot_meta_task::TaskStatus::kSucceeded) << home->error() << "\n" << rig.deviations();
  EXPECT_EQ(rig.deviations(), "");
}

TEST_F(Home, OnlySelectedArmsAreClaimedAndCleared)
{
  Rig rig("unitree_g1");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["groups"] = YAML::Load("[left_arm, right_arm]");
  std::ofstream(path) << yaml;
  const auto pose = robot_meta_task::load_home_pose(rig.model->urdf_model(), path);
  ASSERT_EQ(pose.groups.size(), 2u);
  EXPECT_EQ(joint_count(pose), 14u);
  auto waist = rig.hardware.claim_command_interface("waist_controller/waist_pitch_joint/kp");
  waist.set_value(11.0);
  auto home = robot_meta_task::make_home_task(rig.hardware, rig.model->urdf_model(), path);
  EXPECT_TRUE(rig.hardware.command_interface_is_claimed("left_arm_controller/left_elbow_joint/position"));
  EXPECT_TRUE(rig.hardware.command_interface_is_claimed("right_arm_controller/right_elbow_joint/position"));
  EXPECT_FALSE(rig.hardware.command_interface_is_claimed("left_leg_controller/left_knee_joint/position"));
  EXPECT_FALSE(rig.hardware.command_interface_is_claimed("left_hand_controller/left_hand_thumb_0_joint/position"));
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_DOUBLE_EQ(waist.get_value(), 11.0);
  home->cancel();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  EXPECT_DOUBLE_EQ(waist.get_value(), 11.0);
}

TEST_F(Home, RejectsInvalidSelectionsAndIncompleteSelectedGroups)
{
  Rig rig("none");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  for(const auto* selection : { "[]", "[unknown]", "[waist, waist]", "[left_hand, right_hand]" })
  {
    yaml["home"]["groups"] = YAML::Load(selection);
    std::ofstream(path) << yaml;
    EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), path), std::invalid_argument) << selection;
  }
  yaml["home"]["groups"] = YAML::Load("[waist]");
  yaml["home"]["targets"]["waist"].remove("waist_roll_joint");
  std::ofstream(path) << yaml;
  EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), path), std::invalid_argument);
}

TEST_F(Home, JointMotionRejectsInvalidIncompleteOrMisorderedFrames)
{
  Rig rig("none");
  ASSERT_NO_FATAL_FAILURE(rig.activate());
  auto& group = rig.pose.groups.at("waist");
  robot_meta_task::JointMotion motion(rig.hardware, group);
  const auto kp = group.joints[0].kp;
  group.joints[0].kp = -1.0;
  EXPECT_THROW(motion.command(group.joints), std::invalid_argument);
  group.joints[0].kp = kp;
  std::swap(group.joints[0], group.joints[1]);
  EXPECT_THROW(motion.command(group.joints), std::invalid_argument);
  group.joints.pop_back();
  EXPECT_THROW(motion.command(group.joints), std::invalid_argument);
}

TEST_F(Home, RejectsPartiallyPresentOptionalGroup)
{
  Rig rig("unitree_g1");
  urdf::Model partial;
  ASSERT_TRUE(partial.initString(rig.model->description().urdf_xml));
  ASSERT_EQ(partial.joints_.erase("left_hand_thumb_1_joint"), 1u);
  EXPECT_THROW(robot_meta_task::load_home_pose(partial), std::invalid_argument);
}

TEST_F(Home, RejectsPoseOutsideAssembledModelLimits)
{
  Rig rig("none");
  urdf::Model limited;
  ASSERT_TRUE(limited.initString(rig.model->description().urdf_xml));
  limited.joints_.at("left_elbow_joint")->limits->upper = 0.1;
  EXPECT_THROW(robot_meta_task::load_home_pose(limited), std::invalid_argument);
}
}  // namespace
