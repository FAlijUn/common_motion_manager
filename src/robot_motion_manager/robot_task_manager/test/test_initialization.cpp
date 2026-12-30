#include <robot_task_manager/robot_task_manager.hpp>
#include <robot_model_interface/curobo/robot_model.hpp>

#include <gtest/gtest.h>

namespace
{
using robot_task_manager::RobotTaskManager;

TEST(TaskManager, LoadsInstalledProfile)
{
  const RobotTaskManager manager;
  EXPECT_EQ(manager.config().robot_body, "unitree_g1");
  EXPECT_EQ(manager.model().base_type(), manager.config().base_type);
  EXPECT_EQ(manager.model().dof(), manager.config().end_effector == "unitree_g1" ? 43u : 29u);
  EXPECT_FALSE(manager.model().description().urdf_xml.empty());
}

TEST(TaskManager, LoadsSpecifiedProfileAndOwnsModel)
{
  const RobotTaskManager manager(std::filesystem::path(__FILE__).parent_path() / "curobo.yaml");
  EXPECT_EQ(manager.config().motion_backend, "curobo");
  EXPECT_NE(dynamic_cast<const robot_model_interface::CuRoboRobotModel*>(&manager.model()), nullptr);
  EXPECT_EQ(manager.model().dof(), 43u);
  EXPECT_FALSE(manager.model().is_floating_base());
  EXPECT_EQ(manager.model().total_dof(), 43u);
  EXPECT_NE(manager.model().urdf_model().getJoint("right_hand_thumb_0_joint"), nullptr);
}

TEST(TaskManager, PropagatesConfigFailure)
{
  EXPECT_THROW(RobotTaskManager("missing_robot_config.yaml"), std::runtime_error);
}

TEST(TaskManager, PreviewWorksWithoutARosContextButControlRequiresOne)
{
  RobotTaskManager manager(std::filesystem::path(__FILE__).parent_path() / "control.yaml");
  EXPECT_FALSE(manager.initialize_control());
  EXPECT_EQ(manager.model().dof(), 29u);
  manager.shutdown_control();
}
}  // namespace
