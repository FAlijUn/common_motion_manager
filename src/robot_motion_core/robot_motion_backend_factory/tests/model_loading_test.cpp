#include <gtest/gtest.h>
#include <robot_model_interface/robot_model_helper/robot_model_helper.hpp>
#include <set>
#include <robot_motion_backend_factory/curobo/motion_backend.hpp>
#include <robot_motion_backend_factory/moveit/motion_backend.hpp>
#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <urdf/model.h>

namespace
{
using namespace robot_motion_backend_factory;
namespace fs = std::filesystem;

class TestModel : public RobotModelInterface
{
public:
  void load(const RobotDescription& description) override
  {
    EXPECT_FALSE(description.urdf_xml.empty());
    EXPECT_TRUE(model.initString(description.urdf_xml));
    EXPECT_NE(nullptr, model.getLink("Link_L_Wrist_R"));
    EXPECT_NE(nullptr, model.getLink("Link_R_Wrist_R"));
    EXPECT_EQ(nullptr, model.getLink("Link_L_Gripper"));
    EXPECT_EQ(nullptr, model.getLink("Link_R_Gripper"));
  }

private:
  urdf::Model model;
};

class TestFactory : public RobotMotionBackendFactory
{
  std::unique_ptr<RobotModelInterface> create_model(const robot_common::RobotConfig&) const override
  {
    return std::make_unique<TestModel>();
  }
};

TEST(ModelLoading, InstalledConfigReachesBackend)
{
  auto config = robot_common::load_robot_config();
  config.end_effector = "none";
  const auto uri = "package://robot_description/urdf/H01_E1.2_withshell/urdf/H01_E1.2_withshell.urdf";
  EXPECT_EQ(config.urdf_path, robot_common::resolve_resource(uri, ""));
  EXPECT_EQ(config.urdf_path, robot_common::resolve_resource(config.urdf_path.string(), ""));
  EXPECT_NE(nullptr, TestFactory().load_model(config));
}

TEST(ModelLoading, DetachedToolsRetainWristRelativeFrames)
{
  for(const std::string side : {"L", "R"})
  {
    const auto path = robot_common::resolve_resource(
        "package://robot_tools/model/gripper/urdf/H01_" + side + "_gripper.urdf", "");
    const auto description = load_description({path});
    urdf::Model tool;
    ASSERT_TRUE(tool.initString(description.urdf_xml));
    EXPECT_EQ("Link_" + side + "_Wrist_R", tool.getRoot()->name);
    EXPECT_EQ(4u, tool.joints_.size());
    for(const std::string finger : {"Left", "Right"})
    {
      const auto link = tool.getLink("Link_" + side + "_Gripper_" + finger + "_Finger");
      ASSERT_NE(nullptr, link);
      ASSERT_NE(nullptr, link->visual);
      auto mesh = std::dynamic_pointer_cast<urdf::Mesh>(link->visual->geometry);
      ASSERT_NE(nullptr, mesh);
      EXPECT_TRUE(fs::is_regular_file(robot_common::resolve_resource(mesh->filename, "")));
    }
  }
}

TEST(ModelLoading, AssemblesCalibratedTcpPoseWithoutChangingTheToolUrdf)
{
  const auto profile = robot_common::load_robot_config();
  auto body = load_description({profile.urdf_path});
  auto gripper = robot_common::resolve_end_effector("gripper");
  ASSERT_EQ(2u, gripper.tcp_offsets.size());
  auto& tcp = gripper.tcp_offsets.front();
  tcp.xyz = {.012, -.034, .085};
  tcp.rpy = {.1, -.2, .3};
  robot_model_interface::RobotModelHelper::assemble_end_effector(body, gripper);
  urdf::Model model;
  ASSERT_TRUE(model.initString(body.urdf_xml));
  const auto link = model.getLink(tcp.frame);
  ASSERT_NE(nullptr, link);
  ASSERT_NE(nullptr, link->parent_joint);
  EXPECT_EQ(link->parent_joint->type, urdf::Joint::FIXED);
  EXPECT_EQ(link->parent_joint->parent_link_name, tcp.parent);
  const auto& pose = link->parent_joint->parent_to_joint_origin_transform;
  EXPECT_DOUBLE_EQ(pose.position.x, tcp.xyz[0]);
  EXPECT_DOUBLE_EQ(pose.position.y, tcp.xyz[1]);
  EXPECT_DOUBLE_EQ(pose.position.z, tcp.xyz[2]);
  double roll, pitch, yaw;
  pose.rotation.getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, tcp.rpy[0], 1e-12);
  EXPECT_NEAR(pitch, tcp.rpy[1], 1e-12);
  EXPECT_NEAR(yaw, tcp.rpy[2], 1e-12);

  const auto valid_xml = body.urdf_xml;
  gripper.urdfs.clear();
  tcp.parent = "missing_parent";
  EXPECT_THROW(robot_model_interface::RobotModelHelper::assemble_end_effector(body, gripper), std::runtime_error);
  EXPECT_EQ(body.urdf_xml, valid_xml);
}

TEST(ModelLoading, MoveItBackendOwnsLoadedModel)
{
  const RobotMotionBackendFactory factory;
  auto config = robot_common::load_robot_config();
  config.motion_backend = "moveit";
  for(const std::string selection : {"none", "gripper"})
  {
    config.end_effector = selection;
    const bool attached = selection == "gripper";
    const auto backend = factory.load_backend(config);
    const auto* moveit = dynamic_cast<const MoveItMotionBackend*>(backend.get());
    ASSERT_NE(moveit, nullptr);
    const auto& model = moveit->robot_model().native_model();
    EXPECT_EQ(model.getName(), backend->description().robot_name);
    EXPECT_EQ(model.getLinkModelCount(), attached ? 42u : 32u);
    EXPECT_EQ(model.getVariableCount(), attached ? 37u : 31u);
    for(const std::string side : {"L", "R"})
    {
      const auto name = "Link_" + side + "_Gripper";
      EXPECT_EQ(model.hasLinkModel(name), attached);
      if(!attached)
      {
        continue;
      }
      const auto* link = model.getLinkModel(name);
      ASSERT_NE(link, nullptr);
      EXPECT_EQ(link->getParentLinkModel()->getName(), "Link_" + side + "_Wrist_R");
      EXPECT_NEAR(link->getJointOriginTransform().translation().y(), side == "L" ? -0.122 : 0.122, 1e-8);
      EXPECT_NEAR(link->getJointOriginTransform().translation().z(), -0.0265, 1e-8);
      for(const std::string finger : {"Left", "Right"})
      {
        const auto* finger_link = model.getLinkModel(name + "_" + finger + "_Finger");
        ASSERT_NE(finger_link, nullptr);
        EXPECT_EQ(finger_link->getParentLinkModel(), link);
        EXPECT_TRUE(fs::is_regular_file(robot_common::resolve_resource(finger_link->getVisualMeshFilename(), "")));
      }
    }
  }
}

TEST(ModelLoading, CuRoboBackendOwnsLoadedModel)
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
  config.motion_backend = "curobo";
  for(const std::string selection : {"none", "gripper"})
  {
    config.end_effector = selection;
    const bool attached = selection == "gripper";
    const auto backend = factory.load_backend(config);
    const auto* curobo = dynamic_cast<const CuRoboMotionBackend*>(backend.get());
    ASSERT_NE(curobo, nullptr);
    const auto& model = curobo->robot_model().native_model();
    EXPECT_EQ(model.info().num_links, attached ? 42 : 32);
    EXPECT_EQ(model.info().num_dof, attached ? 33 : 31);
    std::set<std::string> frames;
    for(int i = 0; i < model.info().num_tool_frames; ++i)
    {
      frames.insert(model.tool_frame_name(i));
    }
    for(const std::string side : {"L", "R"})
    {
      EXPECT_EQ(frames.contains("Link_" + side + "_Gripper"), attached);
      EXPECT_EQ(frames.contains("Link_" + side + "_Wrist_R"), !attached);
    }
  }
}

TEST(ModelLoading, AssemblyErrorsLeaveOriginalXmlIntact)
{
  const auto config = robot_common::load_robot_config();
  auto body = load_description({config.urdf_path});
  const auto original = body.urdf_xml;
  const auto tools = robot_common::resolve_end_effector_urdfs("gripper");
  ASSERT_EQ(tools.size(), 2u);
  EXPECT_THROW(robot_model_interface::RobotModelHelper::attach_tools(body, {tools.front(), tools.front()}), std::runtime_error);
  EXPECT_EQ(body.urdf_xml, original);
  auto lone_tool = load_description({tools.front()});
  EXPECT_THROW(robot_model_interface::RobotModelHelper::attach_tools(lone_tool, {tools.back()}), std::runtime_error);
  EXPECT_THROW(robot_common::resolve_end_effector_urdfs("unknown"), std::invalid_argument);
}

TEST(ModelLoading, RejectsInvalidInputs)
{
  const RobotMotionBackendFactory factory;
  EXPECT_THROW(factory.load_backend({{}, "unknown"}), std::invalid_argument);
  EXPECT_THROW(robot_common::resolve_resource("package://robot_description", ""), std::invalid_argument);
  const auto yaml = robot_common::resolve_resource("package://robot_config/config/robot.yaml", "");
  EXPECT_THROW(load_description({yaml}), std::runtime_error);
  EXPECT_THROW(load_description({yaml.parent_path() / "absent.urdf"}), std::runtime_error);
}
}  // namespace

TEST(SceneFactory, InstalledRobotHasBothInProcessBackends)
{
  auto config = robot_common::load_robot_config();
  const robot_motion_backend_factory::RobotMotionBackendFactory factory;
  for(const std::string name : {"moveit", "curobo"})
  {
    if(name == "curobo")
    {
      int devices = 0;
      auto status = cudaGetDeviceCount(&devices);
      if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
      {
        GTEST_SKIP() << "No CUDA device";
      }
      ASSERT_EQ(status, cudaSuccess);
    }
    config.motion_backend = name;
    auto backend = factory.load_backend(config);
    auto& scene = backend->scene_manager();
    EXPECT_EQ(&scene, &backend->scene_manager());
    scene.add_object({"part", robot_scene_manager_interface::Sphere{0.02}});
    scene.attach_object("part", "Link_L_Wrist_R");
    EXPECT_TRUE(scene.object_pose("part").matrix().allFinite());
    scene.detach_object("part");
    scene.remove_object("part");
  }
}
