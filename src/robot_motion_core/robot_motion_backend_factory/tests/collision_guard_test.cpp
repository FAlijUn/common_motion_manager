#include <algorithm>
#include <robot_collision_interface/collision_guard.hpp>
#include <robot_motion_backend_factory/curobo/motion_backend.hpp>
#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <robot_motion_backend_factory/moveit/motion_backend.hpp>
#include <gtest/gtest.h>

namespace
{
using namespace robot_motion_backend_factory;
using namespace robot_collision_interface;
const robot_model_interface::RobotDescription slider{{}, R"(
<robot name="slider">
  <link name="base"/><link name="hand"/>
  <joint name="slide" type="prismatic"><parent link="base"/><child link="hand"/>
    <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
</robot>)", "slider"};

void check_attached_path(MotionBackend& backend)
{
  auto& scene = backend.scene_manager();
  scene.set_joint_positions({{"slide", -0.75}});
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = -0.75;
  scene.add_object({"part", robot_scene_manager_interface::Sphere{0.03}, pose});
  scene.attach_object("part", "hand");
  scene.add_object({"fixture", robot_scene_manager_interface::Sphere{0.03}});

  CollisionGuard guard(backend.collision_checker({0.125, 9}));
  const JointPositions left{{"slide", -0.5}}, right{{"slide", 0.5}};
  EXPECT_TRUE(guard.evaluate(left, left).allowed);
  EXPECT_TRUE(guard.evaluate(right, right).allowed);
  const auto crossing = guard.evaluate(left, right);
  EXPECT_FALSE(crossing.allowed);
  EXPECT_EQ(crossing.report.status, CheckStatus::Collision);
  EXPECT_EQ(crossing.report.collision_fraction, 0.5);
  EXPECT_NEAR(scene.object_pose("part").translation().x(), -0.75, 1e-6);
  EXPECT_FALSE(scene.in_collision());

  scene.set_collision_allowed("part", "fixture", true);
  EXPECT_TRUE(guard.evaluate(left, right).allowed);
  EXPECT_EQ(guard.evaluate({{"unknown", 0}}, {{"unknown", 0}}).report.status, CheckStatus::InvalidInput);
  EXPECT_NEAR(scene.object_pose("part").translation().x(), -0.75, 1e-6);
}

class H01GripperCollision : public testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    auto config = robot_common::load_robot_config();
    config.end_effector = "gripper";
    config.motion_backend = GetParam();
    if(config.motion_backend == "curobo")
    {
      int devices = 0;
      auto status = cudaGetDeviceCount(&devices);
      if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
      {
        GTEST_SKIP();
      }
      ASSERT_EQ(status, cudaSuccess);
    }
    backend = RobotMotionBackendFactory().load_backend(config);
  }

  std::unique_ptr<MotionBackend> backend;
};

TEST_P(H01GripperCollision, SameArmExclusionsKeepCrossArmAndBodyChecks)
{
  auto& scene = backend->scene_manager();
  EXPECT_FALSE(scene.in_collision_at({}));
  for(const std::string side : { "L", "R" })
  {
    SCOPED_TRACE(side);
    const auto link = "Link_" + side + "_";
    const auto joint = "Joint_" + side + "_";
    const double sign = side == "L" ? 1. : -1.;
    // A folded forearm overlaps its own upper arm. Re-enable just that pair as a positive control.
    const JointPositions folded{ { joint + "Elbow_P", sign * 2.15 } };
    EXPECT_FALSE(scene.in_collision_at(folded));
    scene.set_collision_allowed(link + "Shoulder_Y", link + "Wrist_P", false);
    EXPECT_TRUE(scene.in_collision_at(folded));
    scene.set_collision_allowed(link + "Shoulder_Y", link + "Wrist_P", true);

    const JointPositions inward{ { joint + "Shoulder_R", -sign * 1.2 }, { joint + "Shoulder_Y", sign },
                                 { joint + "Elbow_P", sign * 2. } };
    const auto contacts = scene.collision_query().clearance_violations(inward, 0.);
    EXPECT_TRUE(contacts.contains({ link + "Wrist_P", "Link_Waist" }));
    EXPECT_TRUE(scene.in_collision_at(inward));
  }

  const JointPositions crossed{ { "Joint_L_Shoulder_R", .8 }, { "Joint_R_Shoulder_R", -.8 },
                                { "Joint_L_Shoulder_Y", -1.57 }, { "Joint_R_Shoulder_Y", 1.57 },
                                { "Joint_L_Elbow_P", 1.5 }, { "Joint_R_Elbow_P", -1.5 } };
  EXPECT_TRUE(scene.in_collision_at(crossed));
  const auto contacts = scene.collision_query().clearance_violations(crossed, 0.);
  EXPECT_TRUE(contacts.contains({ "Link_L_Gripper", "Link_R_Gripper" }));
}

TEST_P(H01GripperCollision, ShoulderToElbowHasNoGapForWorldObstacles)
{
  auto& scene = backend->scene_manager();
  for(const std::string side : { "L", "R" })
  {
    const auto prefix = "Link_" + side + "_";
    auto fk = backend->create_kinematics({ {}, { prefix + "Shoulder_Y" } });
    const auto frames = fk->evaluate(Eigen::VectorXd::Zero(fk->full_joint_names().size()));
    // At zero pose the upper arm runs along local Z from the shoulder roll axis to the elbow.
    auto probe = Eigen::Isometry3d::Identity();
    for(int mm = -139; mm <= 181; mm += 5)
    {
      SCOPED_TRACE(side + " at " + std::to_string(mm) + " mm");
      probe.translation() = frames[0].root_T_tcp * Eigen::Vector3d(0., 0., mm * .001);
      scene.add_object({ "arm_probe", robot_scene_manager_interface::Sphere{ .002 }, probe });
      EXPECT_TRUE(scene.in_collision_at({}));
      scene.remove_object("arm_probe");
    }
    EXPECT_FALSE(scene.in_collision_at({}));
  }
}

TEST_P(H01GripperCollision, MovingPadsAndMountingPlate)
{
  auto& scene = backend->scene_manager();
  for(const std::string side : {"L", "R"})
  {
    auto base = "Link_" + side + "_Gripper";
    auto opening = "Joint_" + side + "_Gripper_Opening";
    auto fk = backend->create_kinematics({{}, {base, base + "_Left_Finger", base + "_Right_Finger", base + "_TCP"}});
    Eigen::VectorXd q = Eigen::VectorXd::Zero(fk->full_joint_names().size());
    const auto& names = fk->full_joint_names();
    const auto joint = std::find(names.begin(), names.end(), opening);
    ASSERT_NE(joint, names.end());
    for(double width : {0., .035, .07})
    {
      q[joint - names.begin()] = width;
      const auto poses = fk->evaluate(q);
      const double left_y = side == "L" ? .0041 : -.0041;
      const Eigen::Vector3d left = poses[1].root_T_tcp * Eigen::Vector3d(0., left_y, .0339 + .0764 / 2.);
      const Eigen::Vector3d right = poses[2].root_T_tcp * Eigen::Vector3d(0., -left_y, .0339 + .0764 / 2.);
      EXPECT_LT((poses[3].root_T_tcp.translation() - .5 * (left + right)).norm(), 2e-6);
      EXPECT_TRUE(poses[3].root_T_tcp.linear().isApprox(poses[0].root_T_tcp.linear(), 1e-6));
    }
    q.setZero();
    auto frames = fk->evaluate(q);
    auto probe = [&](std::size_t frame, Eigen::Vector3d local) {
      auto pose = Eigen::Isometry3d::Identity();
      pose.translation() = frames[frame].root_T_tcp * local;
      scene.add_object({"probe", robot_scene_manager_interface::Sphere{0.001}, pose});
    };
    for(unsigned i : {1u, 2u})
    {
      SCOPED_TRACE(base + (i == 1 ? "_Left_Finger" : "_Right_Finger"));
      const double y = (side == "L") == (i == 1) ? 0.0041 : -0.0041;
      probe(i, {0, y, 0.065});
      EXPECT_TRUE(scene.in_collision_at({{opening, 0}}));
      EXPECT_FALSE(scene.in_collision_at({{opening, 0.07}}));
      scene.remove_object("probe");
      probe(i, {0.020, y, 0.065});
      EXPECT_FALSE(scene.in_collision_at({{opening, 0}}));
      scene.remove_object("probe");
    }
    probe(0, {0, 0.065, -0.0095});
    EXPECT_TRUE(scene.in_collision_at({{opening, 0.03}}));
    scene.remove_object("probe");
    probe(0, {0.040, 0.065, -0.0095});
    EXPECT_FALSE(scene.in_collision_at({{opening, 0.03}}));
    scene.remove_object("probe");
  }
}
INSTANTIATE_TEST_SUITE_P(Backends, H01GripperCollision, testing::Values("moveit", "curobo"));

TEST(MotionCollisionGuard, MoveIt)
{
  MoveItMotionBackend backend(slider);
  check_attached_path(backend);
}

TEST(MotionCollisionGuard, CuRobo)
{
  int devices = 0;
  auto status = cudaGetDeviceCount(&devices);
  if(status == cudaErrorNoDevice || (status == cudaSuccess && devices == 0))
  {
    GTEST_SKIP();
  }
  ASSERT_EQ(status, cudaSuccess);
  CuRoboMotionBackend backend(slider);
  check_attached_path(backend);
}
}  // namespace
