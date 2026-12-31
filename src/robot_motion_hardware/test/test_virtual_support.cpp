#include <robot_mujoco_hardware/virtual_support.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
robot_mujoco_model::MujocoModel make_scene(robot_config::BaseType base = robot_config::BaseType::kFloating)
{
  const auto robot = robot_model_interface::RobotModelFactory::create({ "moveit", "unitree_g1", "none", base });
  return robot_mujoco_model::MujocoModel(robot->world_description());
}

TEST(VirtualSupport, SuspendsPassiveG1LiftsLowersAndReleases)
{
  auto scene = make_scene();
  auto& data = scene.data();
  const auto& model = scene.model();
  robot_motion_hardware::VirtualSupport support(scene);
  const double initial = support.height();
  ASSERT_FALSE(support.enabled());
  EXPECT_FALSE(support.set_target_height(0.1));
  ASSERT_TRUE(support.enable());
  ASSERT_TRUE(support.update());
  EXPECT_NEAR(data.qfrc_applied[2], -mj_getTotalmass(&model) * model.opt.gravity[2], 1e-8);
  scene.step();
  const auto advance = [&](double seconds) {
    const int count = std::lround(seconds / model.opt.timestep);
    for(int i = 0; i < count; ++i)
    {
      ASSERT_TRUE(support.update());
      ASSERT_GE(data.qfrc_applied[2], 0.0);
      ASSERT_LE(mju_norm3(data.qfrc_applied), 900.0 + 1e-9);
      ASSERT_LE(mju_norm3(data.qfrc_applied + 3), 150.0 + 1e-9);
      scene.step();
    }
    for(const auto& warning : data.warning)
    {
      EXPECT_EQ(warning.number, 0);
    }
    EXPECT_NEAR(data.qpos[0], 0.0, 0.02);
    EXPECT_NEAR(data.qpos[1], 0.0, 0.02);
    EXPECT_GT(std::abs(data.qpos[3]), 0.99);
    EXPECT_NEAR(support.height(), support.target_height(), 0.01);
  };

  ASSERT_NO_FATAL_FAILURE(advance(2.0 - model.opt.timestep));
  const int elbow = mj_name2id(&model, mjOBJ_JOINT, "left_elbow_joint");
  ASSERT_GE(elbow, 0);
  EXPECT_GT(std::abs(data.qpos[model.jnt_qposadr[elbow]]), 0.1);
  ASSERT_TRUE(support.set_target_height(initial + 0.15));
  ASSERT_TRUE(support.enable());  // Repeated enable must not recapture the target.
  ASSERT_TRUE(support.update());
  EXPECT_NEAR(support.reference_height(), initial + 0.1 * model.opt.timestep, 1e-12);
  scene.step();
  ASSERT_NO_FATAL_FAILURE(advance(2.5));
  ASSERT_TRUE(support.set_target_height(initial + 0.08));
  ASSERT_NO_FATAL_FAILURE(advance(1.5));
  const double held = support.height();
  support.release();
  ASSERT_FALSE(support.enabled());
  for(int i = 0; i < 6; ++i)
  {
    EXPECT_DOUBLE_EQ(data.qfrc_applied[i], 0.0);
  }
  for(int i = 0; i < 50; ++i)
  {
    ASSERT_TRUE(support.update());
    scene.step();
  }
  EXPECT_LT(support.height(), held - 0.01);
  ASSERT_TRUE(support.enable());
  EXPECT_DOUBLE_EQ(support.target_height(), support.height());
}

TEST(VirtualSupport, LimitsWrenchWithoutChangingPoseOrOtherForces)
{
  auto scene = make_scene();
  auto& data = scene.data();
  robot_motion_hardware::VirtualSupportConfig config;
  config.max_force = 400.0;
  config.max_torque = 20.0;
  data.qfrc_applied[6] = 3.0;
  data.xfrc_applied[6] = 5.0;
  {
    robot_motion_hardware::VirtualSupport support(scene, config);
    ASSERT_TRUE(support.enable());
    ASSERT_FALSE(support.set_target_height(std::numeric_limits<double>::infinity()));
    data.qpos[0] += 0.5;
    const double rotation[3]{ 0.4, 0.0, 0.0 };
    mju_quatIntegrate(data.qpos + 3, rotation, 1.0);
    ASSERT_TRUE(support.update());
    EXPECT_DOUBLE_EQ(data.qpos[0], 0.5);
    EXPECT_LT(data.qfrc_applied[0], 0.0);
    EXPECT_GT(data.qfrc_applied[2], 0.0);
    EXPECT_NEAR(mju_norm3(data.qfrc_applied), config.max_force, 1e-9);
    EXPECT_NEAR(data.qfrc_applied[3], -config.max_torque, 1e-9);
    data.qvel[2] = 2.0;
    ASSERT_TRUE(support.update());
    EXPECT_DOUBLE_EQ(data.qvel[2], 2.0);
    EXPECT_DOUBLE_EQ(data.qfrc_applied[2], 0.0);
  }
  EXPECT_TRUE(mju_isZero(data.qfrc_applied, 6));
  EXPECT_DOUBLE_EQ(data.qfrc_applied[6], 3.0);
  EXPECT_DOUBLE_EQ(data.xfrc_applied[6], 5.0);
}

TEST(VirtualSupport, RejectsInvalidAttachmentsAndReleasesOnBadState)
{
  auto fixed = make_scene(robot_config::BaseType::kFixed);
  EXPECT_THROW(robot_motion_hardware::VirtualSupport{ fixed }, std::invalid_argument);
  auto scene = make_scene();
  robot_motion_hardware::VirtualSupportConfig config;
  for(const auto* body : { "unknown", "left_ankle_roll_link" })
  {
    config.body = body;
    EXPECT_THROW(robot_motion_hardware::VirtualSupport(scene, config), std::invalid_argument);
  }
  config.body = "pelvis";
  config.max_lift_speed = 0.0;
  EXPECT_THROW(robot_motion_hardware::VirtualSupport(scene, config), std::invalid_argument);
  robot_motion_hardware::VirtualSupport support(scene);
  ASSERT_TRUE(support.enable());
  ASSERT_TRUE(support.update());
  EXPECT_GT(scene.data().qfrc_applied[2], 0.0);
  scene.data().qvel[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(support.update());
  EXPECT_FALSE(support.enabled());
  EXPECT_TRUE(mju_isZero(scene.data().qfrc_applied, 6));
}
}  // namespace
