#include <robot_controller_manager/robot_controller_manager.hpp>
#include <home/home.hpp>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <robot_mujoco_interfaces/srv/move_support.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <map>
#include <thread>

namespace
{
class HomeSimulation : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  static bool start_suspended_scene()
  {
    const auto node = std::make_shared<rclcpp::Node>("home_scene_test");
    const auto call = [&](const auto& client, const auto& request) {
      if(!client->wait_for_service(std::chrono::seconds(5)))
      {
        return false;
      }
      auto future = client->async_send_request(request);
      return rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(2)) ==
                 rclcpp::FutureReturnCode::SUCCESS &&
             future.get()->success;
    };
    const auto trigger = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto target = std::make_shared<robot_mujoco_interfaces::srv::MoveSupport::Request>();
    target->height = 0.15;
    return call(node->create_client<std_srvs::srv::Trigger>("/mujoco/support/enable"), trigger) &&
           call(node->create_client<robot_mujoco_interfaces::srv::MoveSupport>("/mujoco/support/move"), target) &&
           call(node->create_client<std_srvs::srv::Trigger>("/mujoco/resume"), trigger);
  }

  void run_home(const std::string& tool, bool arms_only, bool suspended = false)
  {
    robot_config::RobotConfig config{ "curobo", "unitree_g1", tool, robot_config::BaseType::kFixed };
    config.hardware.plugin = "robot_motion_hardware/MujocoHardware";
    // Exercise the default G1 power-on sequence as well as immediate activation with tools.
    if(tool == "none" && !arms_only)
    {
      config.hardware.power_on_delay = 2.0;
    }
    if(suspended)
    {
      config.base_type = robot_config::BaseType::kFloating;
      config.hardware.virtual_support.enabled = true;
    }
    const auto model = robot_model_interface::RobotModelFactory::create(config);
    const auto pose = robot_meta_task::load_home_pose(model->urdf_model());
    robot_controller_manager::RobotControllerManager manager;
    ASSERT_TRUE(manager.initialize(config, *model));
    std::jthread scene;
    if(suspended)
    {
      scene = std::jthread([] {
        if(!start_suspended_scene())
        {
          ADD_FAILURE() << "Failed to start the suspended scene";
          rclcpp::shutdown();  // Unblock activation on a service failure.
        }
      });
    }
    ASSERT_TRUE(manager.start());

    robot_meta_task::TaskResources resources;
    resources.connect_robot_state(manager.robot_state());
    resources.connect_motion_targets(manager.motion_targets());
    auto home = robot_meta_task::make_home_task(resources, model->urdf_model(), {},
                                                arms_only ? "upper_body_home.xml" : "home.xml");
    std::map<std::string, robot_meta_task::JointMotion> motions;
    for(const auto& [name, group] : pose.groups)
    {
      if(!arms_only || name == "waist" || name == "left_arm" || name == "right_arm")
      {
        motions.try_emplace(name, resources, group);
      }
    }

    const auto period = std::chrono::milliseconds(2);
    rclcpp::WallRate rate(period);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!resources.read_state() && std::chrono::steady_clock::now() < deadline)
    {
      rate.sleep();
    }
    ASSERT_NE(resources.read_state(), nullptr);

    auto previous = std::chrono::steady_clock::now() - period;
    do
    {
      ASSERT_TRUE(manager.running());
      const auto now = std::chrono::steady_clock::now();
      home->tick(now - previous);
      previous = now;
      if(arms_only)
      {
        motions.at("waist").command(pose.groups.at("waist").joints);
      }
      ASSERT_TRUE(resources.publish()) << home->error();
      rate.sleep();
    } while(home->status() == robot_meta_task::TaskStatus::kRunning);
    ASSERT_EQ(home->status(), robot_meta_task::TaskStatus::kSucceeded) << home->error();

    // Hand off to a separate producer using the same channels, then stop refreshing the watchdog.
    for(int i = 0; i < 200; ++i)
    {
      for(auto& [name, motion] : motions)
      {
        motion.command(pose.groups.at(name).joints);
      }
      ASSERT_TRUE(resources.publish());
      rate.sleep();
    }
    for(const auto& [name, motion] : motions)
    {
      EXPECT_TRUE(motion.settled(pose.groups.at(name).joints, pose.position_tolerance, pose.velocity_tolerance))
          << name;
    }
    const auto elbow = resources.joint_index("left_elbow_joint");
    EXPECT_NE(resources.read_state()->joints[elbow].effort, 0.0);
    EXPECT_EQ(home->tick(period), robot_meta_task::TaskStatus::kSucceeded);
    EXPECT_FALSE(resources.publish());
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    const auto* state = resources.read_state();
    ASSERT_FALSE(state->is_stale(std::chrono::milliseconds(100)));
    // The controller watchdog has cleared its outputs. Hardware now holds the measured pose.
    EXPECT_NE(state->joints[elbow].effort, 0.0);
    EXPECT_NEAR(state->joints[elbow].velocity, 0.0, pose.velocity_tolerance);
    for(const auto& [name, motion] : motions)
    {
      EXPECT_TRUE(motion.settled(pose.groups.at(name).joints, pose.position_tolerance, pose.velocity_tolerance))
          << name;
    }
    manager.stop();
  }
};

TEST_F(HomeSimulation, ReachesAndHandsOffSupportedPoseWithEachTool)
{
  for(const std::string tool : { "none", "unitree_g1_rubber", "unitree_g1" })
  {
    SCOPED_TRACE(tool);
    ASSERT_NO_FATAL_FAILURE(run_home(tool, false));
  }
}

TEST_F(HomeSimulation, ReachesHomeWhileSuspendedAfterPassiveLift)
{
  run_home("none", false, true);
}

TEST_F(HomeSimulation, ReachesArmPoseWithIndependentWaistSupport)
{
  run_home("none", true);
}
}  // namespace
