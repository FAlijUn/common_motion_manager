#include <robot_controller_manager/robot_controller_manager.hpp>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <robot_config/config_load.hpp>

#include <chrono>
#include <thread>

namespace
{
class ControllerManager : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    config = robot_config::ConfigLoad::load_robot_config();
    // Tests must never load a driver selected for a physical robot.
    config.base_type = robot_config::BaseType::kFixed;
    config.hardware = { "robot_motion_hardware/MujocoHardware" };
    config.controller_manager = { 500.0, 0 };
    model = robot_model_interface::RobotModelFactory::create(config);
  }

  void TearDown() override
  {
    manager.stop();
    if(rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  robot_config::RobotConfig config;
  std::unique_ptr<robot_model_interface::RobotModelInterface> model;
  robot_controller_manager::RobotControllerManager manager;
};

TEST(ControllerSwitchResult, OnlySuccessAndFailureAreTerminal)
{
  robot_controller_manager::ControllerSwitchResult result;
  result.status = robot_controller_manager::ControllerSwitchStatus::kPending;
  EXPECT_FALSE(result.finished());
  result.status = robot_controller_manager::ControllerSwitchStatus::kRunning;
  EXPECT_FALSE(result.finished());
  result.status = robot_controller_manager::ControllerSwitchStatus::kSucceeded;
  EXPECT_TRUE(result.finished());
  result.status = robot_controller_manager::ControllerSwitchStatus::kFailed;
  EXPECT_TRUE(result.finished());
}

TEST_F(ControllerManager, SwitchSubmissionCannotLeaveAnUnserviceableRequestPending)
{
  const robot_controller_manager::ControllerSwitchRequest request{
    { "lower_body_hold_controller" }, { "lower_body_passthrough_controller" }
  };
  const auto stopped = manager.switch_controllers(request);
  EXPECT_EQ(stopped.status, robot_controller_manager::ControllerSwitchStatus::kFailed);
  EXPECT_EQ(stopped.request_id, 0u);
  EXPECT_FALSE(stopped.message.empty());
  EXPECT_FALSE(manager.switch_result(stopped.request_id));

  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  const auto publisher = manager.motion_targets();
  ASSERT_TRUE(publisher);
  const auto rejected = manager.switch_controllers(request);
  EXPECT_EQ(rejected.status, robot_controller_manager::ControllerSwitchStatus::kFailed);
  EXPECT_EQ(rejected.request_id, 0u);
  EXPECT_FALSE(rejected.message.empty());
  EXPECT_FALSE(manager.switch_result(1));
  EXPECT_TRUE(manager.running());
  EXPECT_EQ(manager.motion_targets(), publisher);
}

TEST_F(ControllerManager, CanStopBeforeFirstStart)
{
  manager.stop();
  ASSERT_TRUE(manager.initialize(config, *model));
  EXPECT_FALSE(manager.running());
  manager.stop();
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.running());
  manager.stop();
  EXPECT_FALSE(manager.running());
}

TEST_F(ControllerManager, FailedHardwareInitializationPreventsStartAndCanBeRetried)
{
  const auto plugin = config.hardware.plugin;
  config.hardware.plugin.clear();
  EXPECT_FALSE(manager.initialize(config, *model));
  EXPECT_FALSE(manager.start());

  config.hardware.plugin = plugin;
  ASSERT_TRUE(manager.initialize(config, *model));
  config.hardware.plugin = "test/MissingHardware";
  EXPECT_FALSE(manager.initialize(config, *model));
  EXPECT_FALSE(manager.start());

  config.hardware.plugin = plugin;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  manager.stop();
}

TEST_F(ControllerManager, CanRestartWithDifferentEndEffectors)
{
  for(const std::string tool : { "unitree_g1", "none" })
  {
    SCOPED_TRACE(tool);
    config.end_effector = tool;
    model = robot_model_interface::RobotModelFactory::create(config);
    ASSERT_TRUE(manager.initialize(config, *model));
    ASSERT_TRUE(manager.start());
    EXPECT_TRUE(manager.running());
    manager.stop();
  }
}

TEST_F(ControllerManager, LoadsInstalledConfigAndRestarts)
{
  EXPECT_FALSE(manager.running());
  EXPECT_FALSE(manager.start());
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.running());
  EXPECT_FALSE(manager.start());
  EXPECT_FALSE(manager.initialize(config, *model));
  manager.stop();
  EXPECT_FALSE(manager.running());
  manager.stop();
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.running());
  manager.stop();
}

TEST_F(ControllerManager, CanReconfigureRateAfterStop)
{
  config.controller_manager.update_rate = 50.0;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  manager.stop();
  config.controller_manager.update_rate = 250.0;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.running());
  manager.stop();
}

TEST_F(ControllerManager, ContinuesRunningWhenSchedulerRejectsPriority)
{
  // Linux rejects FIFO priority 100 even when the process can request real-time scheduling.
  config.controller_manager.thread_priority = 100;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  EXPECT_TRUE(manager.running());
  manager.stop();
  EXPECT_FALSE(manager.running());
}

TEST_F(ControllerManager, StartsWithOrWithoutRealtimePermissions)
{
  config.controller_manager.thread_priority = 1;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  EXPECT_TRUE(manager.running());
  manager.stop();
  config.controller_manager.thread_priority = 0;
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  manager.stop();
  EXPECT_FALSE(manager.running());
}

TEST_F(ControllerManager, ShutdownInterruptsPassivePowerOn)
{
  config.base_type = robot_config::BaseType::kFloating;
  config.hardware.virtual_support.enabled = true;
  config.hardware.power_on_delay = 5.0;
  model = robot_model_interface::RobotModelFactory::create(config);
  ASSERT_TRUE(manager.initialize(config, *model));
  auto observer = std::make_shared<rclcpp::Node>("scene_shutdown_test");
  std::jthread shutdown([&] {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(!observer->get_service_names_and_types().contains("/mujoco/support/enable") &&
          std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(observer->get_service_names_and_types().contains("/mujoco/support/enable"));
    rclcpp::shutdown();
  });
  EXPECT_FALSE(manager.start());
  EXPECT_FALSE(manager.running());
}

TEST_F(ControllerManager, StopsOnRosShutdown)
{
  ASSERT_TRUE(manager.initialize(config, *model));
  ASSERT_TRUE(manager.start());
  rclcpp::shutdown();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while(manager.running() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_FALSE(manager.running());
  manager.stop();
  EXPECT_FALSE(manager.start());
}

TEST_F(ControllerManager, DestructionJoinsActiveThread)
{
  robot_controller_manager::RobotControllerManager local;
  ASSERT_TRUE(local.initialize(config, *model));
  ASSERT_TRUE(local.start());
  ASSERT_TRUE(local.running());
}
}  // namespace
