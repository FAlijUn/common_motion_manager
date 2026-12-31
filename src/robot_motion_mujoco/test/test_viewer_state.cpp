#include "viewer_state.hpp"
#include <robot_mujoco_model/mujoco_model.hpp>

#include <gtest/gtest.h>

#include <limits>

namespace
{
TEST(ViewerState, MirrorsFullPoseWithoutAdvancingSimulation)
{
  for(const auto base : { robot_model_interface::BaseType::kFixed, robot_model_interface::BaseType::kFloating })
  {
    const auto robot = robot_model_interface::RobotModelFactory::create({ "moveit", "unitree_g1", "none", base });
    robot_mujoco_model::MujocoModel scene(robot->world_description());
    const auto& model = scene.model();
    const auto& data = scene.data();
    robot_mujoco_interfaces::msg::MujocoState frame;
    frame.time = 1.75;
    frame.qpos.assign(data.qpos, data.qpos + model.nq);
    frame.qvel.assign(data.qvel, data.qvel + model.nv);
    frame.qpos.back() = 0.25;
    frame.qvel.back() = -0.2;
    const int pelvis = mj_name2id(&model, mjOBJ_BODY, "pelvis");
    ASSERT_GT(pelvis, 0);
    const double initial_x = data.xpos[3 * pelvis];
    if(base == robot_model_interface::BaseType::kFloating)
    {
      frame.qpos[0] += 0.4;
    }
    ASSERT_TRUE(robot_motion_mujoco::apply_state(model, scene.data(), frame));
    EXPECT_DOUBLE_EQ(data.time, frame.time);
    EXPECT_DOUBLE_EQ(data.qpos[model.nq - 1], 0.25);
    EXPECT_DOUBLE_EQ(data.qvel[model.nv - 1], -0.2);
    EXPECT_NEAR(data.xpos[3 * pelvis], initial_x + (base == robot_model_interface::BaseType::kFloating ? 0.4 : 0.0),
                1e-10);
  }
}

TEST(ViewerState, RejectsBadFramesWithoutChangingTheDisplayedState)
{
  const auto robot = robot_model_interface::RobotModelFactory::create(
      { "moveit", "unitree_g1", "none", robot_model_interface::BaseType::kFloating });
  robot_mujoco_model::MujocoModel scene(robot->world_description());
  const auto& model = scene.model();
  const auto& data = scene.data();
  robot_mujoco_interfaces::msg::MujocoState frame;
  frame.time = 2.0;
  frame.qpos.resize(model.nq);
  frame.qvel.resize(model.nv);
  frame.qpos[0] = 1.0;
  EXPECT_FALSE(robot_motion_mujoco::apply_state(model, scene.data(), frame));  // Zero quaternion.
  frame.qpos[3] = 1.0;
  frame.qvel.pop_back();
  EXPECT_FALSE(robot_motion_mujoco::apply_state(model, scene.data(), frame));
  frame.qvel.push_back(std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(robot_motion_mujoco::apply_state(model, scene.data(), frame));
  EXPECT_DOUBLE_EQ(data.time, 0.0);
  EXPECT_DOUBLE_EQ(data.qpos[0], model.qpos0[0]);
}
}  // namespace
