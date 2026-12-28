#include <robot_scene_manager_interface/moveit/scene_manager.hpp>
#include <robot_scene_manager_interface/curobo/scene_manager.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>
#include <moveit/collision_detection/collision_plugin_cache.h>
#include <moveit/collision_detection_fcl/collision_detector_allocator_fcl.h>
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <cuda_runtime_api.h>
#include <gtest/gtest.h>

using namespace robot_scene_manager_interface;

TEST(SceneManager, ChecksRobotAgainstWorldWithoutRosInitialization)
{
  robot_model_interface::MoveItRobotModel model;
  EXPECT_THROW(MoveItSceneManager{model}, std::logic_error);
  model.load({{}, R"(<robot name="slider">
    <link name="base"/><link name="tip"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
    <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/><axis xyz="1 0 0"/>
      <limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)", "slider"});

  MoveItSceneManager manager(model);
  SceneManagerInterface& backend = manager;
  auto scene = manager.native_scene();
  EXPECT_EQ(scene->getRobotModel(), model.native_model_ptr());
  EXPECT_EQ(scene->getCollisionDetectorName(), collision_detection::CollisionDetectorAllocatorFCL::NAME);
  EXPECT_FALSE(backend.in_collision());

  auto world = scene->getWorldNonConst();
  world->addToObject("obstacle", std::make_shared<shapes::Sphere>(0.1), Eigen::Isometry3d::Identity());
  EXPECT_TRUE(backend.in_collision());
  scene->getCurrentStateNonConst().setVariablePosition("slide", 0.5);
  EXPECT_FALSE(backend.in_collision());
  scene->getCurrentStateNonConst().setVariablePosition("slide", 0.0);
  ASSERT_TRUE(world->removeObject("obstacle"));
  EXPECT_FALSE(backend.in_collision());
}

TEST(SceneManager, ResolvesVendoredFclPlugin)
{
  robot_model_interface::MoveItRobotModel model;
  model.load({{}, R"(<robot name="base"><link name="base"/></robot>)", "base"});
  MoveItSceneManager manager(model);
  collision_detection::CollisionPluginCache plugins;
  EXPECT_TRUE(plugins.activate("FCL", manager.native_scene()));
}

namespace
{
const robot_model_interface::RobotDescription gripper{{}, R"(
<robot name="gripper">
  <link name="base"/><link name="hand"/><link name="finger">
    <collision><geometry><sphere radius=".04"/></geometry></collision>
  </link>
  <joint name="slide" type="prismatic"><parent link="base"/><child link="hand"/>
    <axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint>
  <joint name="fixed" type="fixed"><parent link="hand"/><child link="finger"/></joint>
</robot>)", "gripper"};

Eigen::Isometry3d at(double x)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = x;
  return pose;
}

void exercise_pick_and_place(SceneManagerInterface& scene)
{
  auto rotated = at(0.35);
  rotated.rotate(Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ()));
  scene.add_object({"bar", Box{{0.08, 0.8, 0.1}}, rotated});
  EXPECT_TRUE(scene.in_collision());
  scene.move_object("bar", at(0.35));
  EXPECT_FALSE(scene.in_collision());
  scene.remove_object("bar");
  scene.add_object({"part", Sphere{0.05}, at(0.06)});
  scene.add_object({"fixture", Box{{0.08, 0.20, 0.20}}, at(1.14)});
  EXPECT_TRUE(scene.in_collision());
  scene.set_collision_allowed("part", "finger", true);
  EXPECT_FALSE(scene.in_collision());
  scene.add_object({"unrelated", Sphere{0.02}, at(0.01)});
  EXPECT_TRUE(scene.in_collision());
  scene.remove_object("unrelated");
  scene.set_collision_allowed("part", "finger", false);
  EXPECT_TRUE(scene.in_collision());
  EXPECT_THROW(scene.move_object("missing", at(0)), std::exception);
  EXPECT_THROW(scene.attach_object("part", "hand", {"missing"}), std::exception);
  EXPECT_THROW(scene.detach_object(""), std::exception);
  scene.attach_object("part", "hand", {"finger"});
  EXPECT_FALSE(scene.in_collision());
  EXPECT_THROW(scene.remove_object("part"), std::exception);
  scene.set_joint_positions({{"slide", 1}});
  EXPECT_NEAR(scene.object_pose("part").translation().x(), 1.06, 1e-5);
  EXPECT_TRUE(scene.in_collision());  // Only the held part overlaps the fixture.
  scene.move_object("fixture", at(1.8));
  EXPECT_FALSE(scene.in_collision());
  scene.remove_object("fixture");
  scene.detach_object("part");
  scene.set_joint_positions({{"slide", 0}});
  EXPECT_NEAR(scene.object_pose("part").translation().x(), 1.06, 1e-5);
  EXPECT_FALSE(scene.in_collision());
  scene.remove_object("part");
  scene.add_object({"part", Cylinder{0.1, 0.2}, at(0)});
  EXPECT_TRUE(scene.in_collision());
  scene.remove_object("part");
  EXPECT_FALSE(scene.in_collision());
  for(int i = 0; i < 4; ++i)
  {
    scene.add_object({"reuse", Cylinder{0.1, 0.2}, at(0)});
    scene.remove_object("reuse");
  }
}
}  // namespace

TEST(SceneManager, MoveItPickAndPlace)
{
  robot_model_interface::MoveItRobotModel model;
  model.load(gripper);
  MoveItSceneManager scene(model);
  exercise_pick_and_place(scene);
}

TEST(SceneManager, CuRoboPickAndPlace)
{
  int devices = 0;
  auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
  {
    GTEST_SKIP() << "No CUDA device";
  }
  ASSERT_EQ(status, cudaSuccess);
  curobo::robot::SceneConfig config;
  config.max_capsules = 2;
  config.max_cylinders = config.max_cuboids = 1;
  CuRoboSceneManager scene(gripper, config);
  exercise_pick_and_place(scene);
}

TEST(SceneManager, RobotSelfCollisionAndPairRules)
{
  auto description = gripper;
  description.urdf_xml.replace(description.urdf_xml.find("<link name=\"base\"/>"),
      std::string("<link name=\"base\"/>").size(),
      R"(<link name="base"><collision><geometry><sphere radius=".05"/></geometry></collision></link>)");
  description.srdf_xml = R"(<robot name="gripper"><disable_collisions link1="base" link2="finger" reason="test"/></robot>)";
  auto exercise = [](SceneManagerInterface& scene) {
    EXPECT_FALSE(scene.in_collision());
    scene.set_collision_allowed("finger", "base", false);
    EXPECT_TRUE(scene.in_collision());
    scene.set_joint_positions({{"slide", 0.2}});
    EXPECT_FALSE(scene.in_collision());
    EXPECT_THROW(scene.set_joint_positions({{"slide", 0.0}, {"unknown", 1.0}}), std::invalid_argument);
    EXPECT_FALSE(scene.in_collision());
  };
  robot_model_interface::MoveItRobotModel model;
  model.load(description);
  MoveItSceneManager moveit(model);
  exercise(moveit);
  int devices = 0;
  auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
  {
    GTEST_SKIP() << "No CUDA device";
  }
  ASSERT_EQ(status, cudaSuccess);
  CuRoboSceneManager curobo(description);
  exercise(curobo);
}

TEST(SceneManager, CuRoboSphereAgainstFiniteCylinder)
{
  int devices = 0;
  const auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
  {
    GTEST_SKIP() << "No CUDA device";
  }
  ASSERT_EQ(status, cudaSuccess);

  const robot_model_interface::RobotDescription description{{}, R"(
    <robot name="probe">
      <link name="base"><collision><origin xyz=".25 0 0" rpy="1.5707963267948966 0 0"/>
        <geometry><cylinder radius=".125" length=".5"/></geometry></collision></link>
      <link name="x"/><link name="ball"><collision><geometry><sphere radius=".0625"/></geometry></collision></link>
      <joint name="radial" type="prismatic"><parent link="base"/><child link="x"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="axial" type="prismatic"><parent link="x"/><child link="ball"/><axis xyz="0 -1 0"/>
        <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
    </robot>)", "probe"};
  CuRoboSceneManager scene(description);
  auto check = [&](double radial, double axial, bool expected) {
    scene.set_joint_positions({{"radial", 0.25 + radial}, {"axial", axial}});
    EXPECT_EQ(scene.in_collision(), expected) << "radial=" << radial << " axial=" << axial;
  };
  check(0, 0, true);
  check(0, 0.3125, true);       // Tangent to the positive end cap.
  check(0, -0.32, false);       // Inside the old end sphere, beyond the negative cap.
  check(0.1875, 0, true);       // Tangent to the side.
  check(0.19, 0, false);
  check(0.165, 0.29, true);     // Distance to the circular rim is sqrt(2) * .04.
  check(0.17, 0.295, false);
  scene.set_collision_allowed("base", "ball", true);
  check(0, 0, false);
}

TEST(SceneManager, CuRoboFiniteCylinderPairs)
{
  int devices = 0;
  const auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
  {
    GTEST_SKIP() << "No CUDA device";
  }
  ASSERT_EQ(status, cudaSuccess);
  const robot_model_interface::RobotDescription description{{}, R"(
    <robot name="pair">
      <link name="base"><collision><geometry><cylinder radius=".125" length=".5"/></geometry></collision></link>
      <link name="hand"/>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="hand"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
    </robot>)", "pair"};
  CuRoboSceneManager scene(description);
  auto check = [&](double angle, double y, double z, bool expected) {
    SCOPED_TRACE(::testing::Message() << "angle=" << angle << ", y=" << y << ", z=" << z);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.rotate(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()));
    pose.translation() = Eigen::Vector3d(0, y, z);
    scene.add_object({"part", Cylinder{0.0625, 0.25}, pose});
    scene.attach_object("part", "hand");
    EXPECT_EQ(scene.in_collision(), expected);
    scene.detach_object("part");
    scene.remove_object("part");
  };
  check(0, 0, 0, true);               // Containment.
  check(0, 0, 0.375, true);           // Coplanar caps.
  check(0, 0, 0.376, false);          // Separated caps, overlapping sphere covers.
  check(0, 0.1875, 0, true);          // Parallel sides touching.
  check(0, 0.1885, 0, false);
  const double half_pi = std::acos(-1.0) / 2;
  check(half_pi, 0.1875, 0, true);    // Tangent sides on skew axes.
  check(half_pi, 0.1885, 0, false);
  const double tilt = half_pi / 2;
  const double cap_contact = 0.25 + 0.125 * std::cos(tilt) + 0.0625 * std::sin(tilt);
  check(tilt, 0, cap_contact - 0.001, true);
  check(tilt, 0, cap_contact, true);   // Inclined rim touches a flat cap.
  check(tilt, 0, cap_contact + 0.001, false);
}
