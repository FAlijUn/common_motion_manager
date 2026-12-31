#include <home/home.hpp>
#include <robot_meta_task/task_factory.hpp>

#include <gtest/gtest.h>
#include <robot_model_interface/robot_model.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <utility>

namespace
{
const auto period = std::chrono::milliseconds(2);

class Home : public testing::Test
{
protected:
  const std::filesystem::path path = std::filesystem::path(testing::TempDir()) / "g1_home_test.yaml";

  void TearDown() override
  {
    std::filesystem::remove(path);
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

class Channels final : public robot_common::RobotStateReader, public robot_common::MotionTargetPublisher,
                       public robot_common::ControllerSwitcher
{
public:
  Channels(const std::vector<std::string>& joints, const robot_meta_task::HomePose& pose)
    : RobotStateReader(joints), state(joints)
  {
    for(const auto& [name, group] : pose.groups)
    {
      auto& target = groups.emplace_back();
      target.controller = group.controller;
      for(const auto& joint : group.joints)
      {
        target.joints.push_back({ joint.joint });
        state.joints.position[joint_index(joint.joint)] = joint.position;
      }
    }
  }

  const std::vector<robot_common::MotionTarget>& layout() const noexcept override
  {
    return groups;
  }

  bool publish(const std::vector<robot_common::MotionTarget>& targets) override
  {
    published.clear();
    for(const auto& target : targets)
    {
      if(!published.emplace(target.controller, target).second)
      {
        return false;
      }
    }
    return true;
  }

  robot_common::ControllerSwitchResult switch_controllers(const robot_common::ControllerSwitchRequest& request) override
  {
    switches.push_back(request);
    return result;
  }

  std::optional<robot_common::ControllerSwitchResult> switch_result(std::uint64_t id) const override
  {
    EXPECT_EQ(id, result.request_id);
    return result;
  }

  std::vector<robot_common::ControllerSwitchRequest> switches;
  robot_common::ControllerSwitchResult result{ 1, robot_common::ControllerSwitchStatus::kSucceeded, {} };
  std::vector<robot_common::MotionTarget> groups;
  std::map<std::string, robot_common::MotionTarget> published;
  robot_common::RobotState state;
  bool pending{};

private:
  const robot_common::RobotState* try_acquire() noexcept override
  {
    if(!pending)
    {
      return nullptr;
    }
    pending = false;
    return &state;
  }
};

class Rig
{
public:
  explicit Rig(const std::string& tool)
    : model(robot_model_interface::RobotModelFactory::create(
          { "curobo", "unitree_g1", tool, robot_config::BaseType::kFixed }))
    , pose(robot_meta_task::load_home_pose(model->urdf_model()))
    , channels(std::make_shared<Channels>(model->actuated_joint_names(), pose))
  {
    resources.connect_robot_state(channels);
    resources.connect_motion_targets(channels);
    resources.connect_controller_switcher(channels);
  }

  void feedback()
  {
    channels->state.stamp = std::chrono::steady_clock::now();
    channels->pending = true;
  }

  void expect_cleared(const robot_meta_task::HomePose& selected) const
  {
    for(const auto& [name, group] : selected.groups)
    {
      const auto& target = channels->published.at(group.controller);
      EXPECT_EQ(target.control_mode, robot_common::ControlMode::kDirect);
      EXPECT_DOUBLE_EQ(target.minimum_duration, 0.0);
      ASSERT_EQ(target.joints.size(), group.joints.size());
      for(const auto& joint : target.joints)
      {
        EXPECT_EQ(joint.position, 0);
        EXPECT_EQ(joint.velocity, 0);
        EXPECT_EQ(joint.effort, 0);
        EXPECT_EQ(joint.kp, 0);
        EXPECT_EQ(joint.kd, 0);
      }
    }
  }

  std::unique_ptr<robot_model_interface::RobotModelInterface> model;
  robot_meta_task::HomePose pose;
  std::shared_ptr<Channels> channels;
  robot_meta_task::TaskResources resources;
};

TEST_F(Home, FactoryCreatesIndependentTreesAndFiltersOnlyTheRequestedRun)
{
  Rig rig("unitree_g1");
  robot_meta_task::TaskFactory factory;
  robot_meta_task::register_home_task(factory, rig.model->urdf_model());
  ASSERT_TRUE(factory.has_task("home"));
  auto arms = factory.create("home", R"({"groups":["left_arm","right_arm"]})", rig.resources);
  ASSERT_EQ(arms->status(), robot_meta_task::TaskStatus::kReady);
  EXPECT_FALSE(rig.resources.publish());
  rig.feedback();
  ASSERT_EQ(arms->tick(period), robot_meta_task::TaskStatus::kRunning);
  ASSERT_EQ(rig.channels->switches.size(), 1u);
  EXPECT_EQ(rig.channels->switches.front().activate, std::vector<std::string>{ "upper_body_passthrough_controller" });
  EXPECT_TRUE(rig.channels->switches.front().auto_deactivate);
  EXPECT_TRUE(rig.channels->switches.front().deactivate.empty());
  ASSERT_TRUE(rig.resources.publish());
  ASSERT_EQ(rig.channels->published.size(), 2u);
  EXPECT_TRUE(rig.channels->published.contains("left_arm_controller"));
  EXPECT_TRUE(rig.channels->published.contains("right_arm_controller"));
  EXPECT_EQ(arms->tick(rig.pose.settle_time), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_EQ(arms->tick(rig.pose.stages.at("upper_body").minimum_duration - rig.pose.settle_time),
            robot_meta_task::TaskStatus::kSucceeded);
  ASSERT_TRUE(rig.resources.publish());

  auto full = factory.create("home", "", rig.resources);
  ASSERT_EQ(full->status(), robot_meta_task::TaskStatus::kReady);
  rig.feedback();
  ASSERT_EQ(full->tick(period), robot_meta_task::TaskStatus::kRunning);
  ASSERT_EQ(rig.channels->switches.size(), 2u);
  EXPECT_EQ(rig.channels->switches.back().activate,
            (std::vector<std::string>{ "hands_passthrough_controller", "lower_body_passthrough_controller",
                                       "upper_body_passthrough_controller" }));
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_EQ(rig.channels->published.size(), rig.pose.groups.size());
  EXPECT_EQ(arms->status(), robot_meta_task::TaskStatus::kSucceeded);
}

TEST_F(Home, WaitsForOneHandoffBeforeCapturingPositionsAndSendingTargets)
{
  Rig rig("none");
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
  rig.feedback();
  rig.channels->result.status = robot_common::ControllerSwitchStatus::kPending;
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_EQ(home->current_stage(), "switch_controllers");
  EXPECT_FALSE(rig.resources.has_motion_targets());
  rig.channels->result.status = robot_common::ControllerSwitchStatus::kRunning;
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_FALSE(rig.resources.has_motion_targets());
  const auto& arm = rig.pose.groups.at("left_arm");
  rig.channels->state.joints.position[rig.resources.joint_index(arm.joints.front().joint)] = -0.42;
  rig.feedback();
  rig.channels->result.status = robot_common::ControllerSwitchStatus::kSucceeded;
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_EQ(home->current_stage(), "lower_body");
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_DOUBLE_EQ(rig.channels->published.at(arm.controller).joints.front().position, -0.42);
  ASSERT_EQ(rig.channels->switches.size(), 1u);
  EXPECT_EQ(rig.channels->switches.front().activate,
            (std::vector<std::string>{ "lower_body_passthrough_controller", "upper_body_passthrough_controller" }));
}

TEST_F(Home, FailedOrCanceledHandoffSendsNoJointCommandsAndDoesNotSwitchBack)
{
  Rig rig("none");
  for(const bool cancel : { false, true })
  {
    auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
    rig.feedback();
    rig.channels->result.status = robot_common::ControllerSwitchStatus::kPending;
    ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
    if(cancel)
    {
      home->cancel();
      EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
    }
    else
    {
      rig.channels->result = { 1, robot_common::ControllerSwitchStatus::kFailed, "handoff failed" };
      EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kFailed);
      EXPECT_EQ(home->error(), "handoff failed");
    }
    EXPECT_FALSE(rig.resources.has_motion_targets());
  }
  EXPECT_EQ(rig.channels->switches.size(), 2u);
  rig.resources.connect_controller_switcher(nullptr);
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
  rig.feedback();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kFailed);
  EXPECT_NE(home->error().find("not connected"), std::string::npos);
  EXPECT_FALSE(rig.resources.has_motion_targets());
}

TEST_F(Home, FactoryRejectsInvalidOrUnavailableGroupsWithoutSendingCommands)
{
  Rig rig("none");
  robot_meta_task::TaskFactory factory;
  robot_meta_task::register_home_task(factory, rig.model->urdf_model());
  for(const auto* input : { R"({"group":["waist"]})", R"({"groups":[]})", R"({"groups":"waist"})", R"({"groups":[1]})",
                            R"({"groups":["waist","waist"]})", R"({"groups":["unknown"]})",
                            R"({"groups":["left_arm","left_hand"]})", R"({"groups":["waist"],"file":"other.yaml"})" })
  {
    EXPECT_THROW(factory.create("home", input, rig.resources), std::invalid_argument) << input;
  }
  EXPECT_FALSE(rig.resources.publish());
  EXPECT_EQ(factory.create("home", "{}", rig.resources)->status(), robot_meta_task::TaskStatus::kReady);
}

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
    robot_mujoco_model::MujocoModel scene(robot->world_description());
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

TEST_F(Home, StagesOneFrameAcrossTheSequenceTransitionAndStopsAfterSuccess)
{
  Rig rig("unitree_g1");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["control_mode"] = "ruckig";
  std::ofstream(path) << yaml;
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model(), path);
  const auto& arm = rig.pose.groups.at("left_arm");
  const auto& leg = rig.pose.groups.at("left_leg");
  auto& shoulder = rig.channels->state.joints.position[rig.resources.joint_index(arm.joints.front().joint)];
  shoulder = -0.3;
  rig.feedback();
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_TRUE(rig.channels->published.empty());
  ASSERT_TRUE(rig.resources.publish());
  const auto& frame = rig.channels->published;
  ASSERT_EQ(frame.size(), rig.pose.groups.size());
  EXPECT_EQ(frame.at(arm.controller).control_mode, robot_common::ControlMode::kRuckig);
  EXPECT_DOUBLE_EQ(frame.at(arm.controller).minimum_duration, 3.0);
  EXPECT_EQ(frame.at(leg.controller).control_mode, robot_common::ControlMode::kRuckig);
  EXPECT_DOUBLE_EQ(frame.at(leg.controller).minimum_duration, 3.0);
  EXPECT_EQ(frame.at(arm.controller).joints.front().position, -0.3);
  EXPECT_EQ(frame.at(leg.controller).joints.front().position, leg.joints.front().position);

  shoulder = arm.joints.front().position;
  rig.feedback();
  ASSERT_EQ(home->tick(rig.pose.stages.at("lower_body").minimum_duration), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  ASSERT_EQ(frame.size(), rig.pose.groups.size());
  EXPECT_EQ(frame.at(arm.controller).control_mode, robot_common::ControlMode::kRuckig);
  EXPECT_DOUBLE_EQ(frame.at(arm.controller).minimum_duration, 3.0);
  EXPECT_EQ(frame.at(arm.controller).joints.front().position, arm.joints.front().position);
  EXPECT_EQ(frame.at(leg.controller).joints.front().kp, leg.joints.front().kp);

  ASSERT_EQ(home->tick(rig.pose.stages.at("upper_body").minimum_duration), robot_meta_task::TaskStatus::kSucceeded);
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_EQ(frame.size(), rig.pose.groups.size());
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kSucceeded);
  EXPECT_FALSE(rig.resources.publish());
}

TEST_F(Home, StandaloneSubtreesOnlyRequireAndCommandTheirOwnGroups)
{
  for(const std::string stage : { "lower_body", "upper_body" })
  {
    Rig rig("unitree_g1");
    const auto& names = rig.pose.stages.at(stage).groups;
    std::vector<robot_common::MotionTarget> selected;
    for(const auto& name : names)
    {
      selected.push_back(rig.resources.motion_target_layout(rig.pose.groups.at(name).controller));
    }
    rig.channels->groups = std::move(selected);
    rig.resources.connect_motion_targets(rig.channels);
    EXPECT_THROW(robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model()), std::invalid_argument);
    auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model(), {}, stage + "_home.xml");
    rig.feedback();
    ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
    ASSERT_EQ(rig.channels->switches.size(), 1u);
    const auto& requested = rig.channels->switches.front().activate;
    if(stage == "lower_body")
    {
      EXPECT_EQ(requested, std::vector<std::string>{ "lower_body_passthrough_controller" });
    }
    else
    {
      EXPECT_EQ(requested, (std::vector<std::string>{ "hands_passthrough_controller",
                                                     "upper_body_passthrough_controller" }));
    }
    ASSERT_TRUE(rig.resources.publish());
    EXPECT_EQ(rig.channels->published.size(), names.size());
    for(const auto& name : names)
    {
      EXPECT_TRUE(rig.channels->published.contains(rig.pose.groups.at(name).controller));
    }
  }
}

TEST_F(Home, RequiresConnectedChannelsAndFreshInitialState)
{
  Rig rig("none");
  robot_meta_task::TaskResources empty;
  EXPECT_THROW(robot_meta_task::make_home_task(empty, rig.model->urdf_model()), std::logic_error);
  for(const std::string tree : { "home.xml", "lower_body_home.xml" })
  {
    auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model(), {}, tree);
    EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kFailed);
    EXPECT_TRUE(rig.channels->switches.empty());
    EXPECT_FALSE(rig.resources.publish());
  }
}

TEST_F(Home, CancelBeforeStartLeavesCommandsUntouched)
{
  Rig rig("none");
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
  home->cancel();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  EXPECT_FALSE(rig.resources.publish());
}

TEST_F(Home, CancelDuringUpperStageClearsCompletedLowerStageToo)
{
  Rig rig("none");
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
  rig.feedback();
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  ASSERT_EQ(home->tick(rig.pose.stages.at("lower_body").minimum_duration), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  home->cancel();
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  ASSERT_TRUE(rig.resources.publish());
  rig.expect_cleared(rig.pose);
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  EXPECT_FALSE(rig.resources.publish());
}

TEST_F(Home, StaleFeedbackOrTimeoutClearsAllParticipatingGroups)
{
  Rig rig("none");
  for(bool stale : { false, true })
  {
    auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model());
    rig.feedback();
    ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
    ASSERT_TRUE(rig.resources.publish());
    if(stale)
    {
      rig.channels->state.stamp -= std::chrono::seconds(1);
      rig.channels->pending = true;
    }
    EXPECT_EQ(home->tick(stale ? period : rig.pose.timeout + period), robot_meta_task::TaskStatus::kFailed);
    EXPECT_NE(home->error().find(stale ? "stale" : "timed out"), std::string::npos);
    ASSERT_TRUE(rig.resources.publish());
    rig.expect_cleared(rig.pose);
  }
}

TEST_F(Home, CancelOnlyClearsSelectedArmsAndPreservesPendingWaist)
{
  Rig rig("unitree_g1");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["groups"] = YAML::Load("[left_arm, right_arm]");
  std::ofstream(path) << yaml;
  const auto pose = robot_meta_task::load_home_pose(rig.model->urdf_model(), path);
  ASSERT_EQ(pose.groups.size(), 2u);
  EXPECT_EQ(joint_count(pose), 14u);
  const auto& waist = rig.pose.groups.at("waist");
  robot_meta_task::JointMotion support(rig.resources, waist);
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model(), path);
  rig.feedback();
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  support.command(waist.joints);
  home->cancel();
  EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kCanceled);
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_EQ(rig.channels->published.size(), 3u);
  EXPECT_EQ(rig.channels->published.at(waist.controller).joints.front().kp, waist.joints.front().kp);
  rig.expect_cleared(pose);
}

TEST_F(Home, ConfiguredJtcAlsoDrivesWaitingGroupsWithTheirOwnDuration)
{
  Rig rig("none");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["control_mode"] = "jtc";
  yaml["home"]["stages"]["upper_body"]["minimum_duration"] = 4.5;
  std::ofstream(path) << yaml;
  auto home = robot_meta_task::make_home_task(rig.resources, rig.model->urdf_model(), path);
  const auto& arm = rig.pose.groups.at("left_arm");
  auto& shoulder = rig.channels->state.joints.position[rig.resources.joint_index(arm.joints.front().joint)];
  shoulder = -0.3;
  rig.feedback();
  ASSERT_EQ(home->tick(period), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  const auto& frame = rig.channels->published;
  EXPECT_EQ(frame.at(arm.controller).control_mode, robot_common::ControlMode::kJtc);
  EXPECT_DOUBLE_EQ(frame.at(arm.controller).minimum_duration, 4.5);
  EXPECT_DOUBLE_EQ(frame.at(arm.controller).joints.front().position, -0.3);
  EXPECT_EQ(frame.at("left_leg_controller").control_mode, robot_common::ControlMode::kJtc);
  EXPECT_DOUBLE_EQ(frame.at("left_leg_controller").minimum_duration, 3.0);
  rig.feedback();
  ASSERT_EQ(home->tick(std::chrono::seconds(3)), robot_meta_task::TaskStatus::kRunning);
  ASSERT_TRUE(rig.resources.publish());
  EXPECT_EQ(frame.at(arm.controller).control_mode, robot_common::ControlMode::kJtc);
  EXPECT_DOUBLE_EQ(frame.at(arm.controller).joints.front().position, arm.joints.front().position);
}

TEST_F(Home, RejectsDirectAndJtcWithoutPositiveDuration)
{
  Rig rig("none");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  for(const auto* mode : { "direct", "unknown" })
  {
    yaml["home"]["control_mode"] = mode;
    std::ofstream(path) << yaml;
    EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), path), std::invalid_argument);
  }
  yaml["home"]["control_mode"] = "jtc";
  yaml["home"]["stages"]["lower_body"]["minimum_duration"] = 0;
  std::ofstream(path) << yaml;
  EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), path), std::invalid_argument);
}

TEST_F(Home, AllowsIndependentMinimumDurationsAndLegacyStageLists)
{
  Rig rig("none");
  auto yaml = YAML::LoadFile(robot_meta_task::home_pose_path("unitree_g1").string());
  yaml["home"]["control_mode"] = "ruckig";
  auto stages = yaml["home"]["stages"];
  stages["lower_body"] = YAML::Load("[left_leg, right_leg, waist]");
  stages["upper_body"]["minimum_duration"] = 4.5;
  std::ofstream(path) << yaml;
  const auto pose = robot_meta_task::load_home_pose(rig.model->urdf_model(), path);
  EXPECT_EQ(pose.stages.at("lower_body").minimum_duration.count(), 0);
  EXPECT_EQ(pose.stages.at("upper_body").minimum_duration, std::chrono::milliseconds(4500));
  stages["upper_body"]["minimum_duration"] = -1.0;
  std::ofstream(path) << yaml;
  EXPECT_THROW(robot_meta_task::load_home_pose(rig.model->urdf_model(), path), std::invalid_argument);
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
  auto& group = rig.pose.groups.at("waist");
  robot_meta_task::JointMotion motion(rig.resources, group);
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
