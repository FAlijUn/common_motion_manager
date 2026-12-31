#include <robot_task_manager/robot_task_manager.hpp>
#include <common/switch_controllers.hpp>

#include <gtest/gtest.h>
#include <rclcpp/utilities.hpp>
#include <robot_controller_manager/robot_controller_manager.hpp>
#include <robot_meta_task/task_factory.hpp>

#include <chrono>
#include <thread>

namespace robot_task_manager
{
class ControlInitializationTest : public testing::Test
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

  static robot_meta_task::TaskResources& resources(RobotTaskManager& manager)
  {
    return manager.resources_;
  }

  static robot_controller_manager::RobotControllerManager& controller(RobotTaskManager& manager)
  {
    return *manager.controller_manager_;
  }

  static void expect_task_stopped(const RobotTaskManager& manager)
  {
    EXPECT_FALSE(manager.running());
    EXPECT_FALSE(manager.task_thread_.joinable());
  }

  static void expect_disconnected(RobotTaskManager& manager)
  {
    EXPECT_FALSE(manager.controller_manager_);
    EXPECT_EQ(manager.resources_.read_state(), nullptr);
    EXPECT_THROW(manager.resources_.joint_index("left_knee_joint"), std::logic_error);
    EXPECT_THROW(manager.resources_.motion_target_layout("left_leg_controller"), std::logic_error);
    EXPECT_FALSE(manager.resources_.publish());
    const auto rejected = manager.resources_.switch_controllers({ { "left_leg_controller" }, {} });
    EXPECT_EQ(rejected.request_id, 0u);
    EXPECT_EQ(rejected.status, robot_common::ControllerSwitchStatus::kFailed);
    EXPECT_FALSE(manager.resources_.switch_result(1));
  }

  static void check_channels(robot_meta_task::TaskResources& task)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!task.read_state() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto* state = task.read_state();
    ASSERT_NE(state, nullptr);
    EXPECT_FALSE(state->is_stale(std::chrono::milliseconds(100)));
    EXPECT_EQ(state->joints.name.size(), 29u);
    EXPECT_LT(task.joint_index("left_knee_joint"), state->joints.name.size());
    const auto& leg = task.motion_target_layout("left_leg_controller");
    ASSERT_EQ(leg.joints.size(), 6u);
    task.add_motion_target(leg);
    EXPECT_TRUE(task.publish());
  }

  void check_final_tick_cancellation(RobotTaskManager& manager)
  {
    // Issue a cancellation inside the last tick to exercise the window before publication.
    manager.task_factory_->register_task("finish", [&](const nlohmann::json&,
                                                       robot_meta_task::TaskResources& resources) {
      BT::BehaviorTreeFactory factory;
      factory.registerSimpleAction("Finish", [&](BT::TreeNode&) {
        auto target = resources.motion_target_layout("left_leg_controller");
        target.joints.front().kp = 12.0;
        resources.add_motion_target(target);
        EXPECT_TRUE(manager.cancel_task());
        return BT::NodeStatus::SUCCESS;
      });
      return std::make_unique<robot_meta_task::TaskRunner>(factory, directory / "single_tick.xml");
    });
    ASSERT_TRUE(manager.start());
    auto goal = std::make_shared<robot_task_msg::action::ExecuteTask::Goal>();
    goal->task_name = "finish";
    ASSERT_TRUE(manager.reserve_task(goal));
    EXPECT_FALSE(manager.reserve_task(goal));
    manager.accept_task();
    robot_task_msg::action::ExecuteTask::Feedback::SharedPtr feedback;
    robot_task_msg::action::ExecuteTask::Result::SharedPtr result;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!result && std::chrono::steady_clock::now() < deadline)
    {
      manager.take_update(feedback, result);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(result);
    EXPECT_EQ(result->error_code, robot_task_msg::action::ExecuteTask::Result::CANCELED) << result->message;
    EXPECT_FALSE(manager.cancel_task());
    manager.stop();
  }

  const std::filesystem::path directory = std::filesystem::path(__FILE__).parent_path();
};

TEST_F(ControlInitializationTest, ConnectsOnceAndReplacesChannelsOnRestart)
{
  RobotTaskManager manager(directory / "control.yaml");
  const auto* model = &manager.model();
  auto& task = resources(manager);
  expect_disconnected(manager);
  manager.shutdown_control();

  ASSERT_TRUE(manager.initialize_control());
  ASSERT_NO_FATAL_FAILURE(check_channels(task));
  const auto version = task.connection_version();
  ASSERT_TRUE(manager.initialize_control());
  EXPECT_EQ(task.connection_version(), version);

  task.add_motion_target(task.motion_target_layout("left_leg_controller"));
  manager.shutdown_control();
  manager.shutdown_control();
  expect_disconnected(manager);
  EXPECT_EQ(&manager.model(), model);

  ASSERT_TRUE(manager.initialize_control());
  EXPECT_GT(task.connection_version(), version);
  EXPECT_FALSE(task.publish());
  ASSERT_NO_FATAL_FAILURE(check_channels(task));
  // Leave the second run active to exercise automatic shutdown.
}

TEST_F(ControlInitializationTest, TaskResourcesSwitchG1ControllersAndCannotReachAnotherRun)
{
  RobotTaskManager manager(directory / "control.yaml");
  ASSERT_TRUE(manager.initialize_control());
  auto& task = resources(manager);
  const std::string lower = "lower_body_passthrough_controller";
  const auto switch_and_check = [&](const robot_common::ControllerSwitchRequest& request) {
    const auto accepted = task.switch_controllers(request);
    ASSERT_NE(accepted.request_id, 0u) << accepted.message;
    EXPECT_EQ(accepted.status, robot_common::ControllerSwitchStatus::kPending);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    auto result = task.switch_result(accepted.request_id);
    while(result && !result->finished() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      result = task.switch_result(accepted.request_id);
    }
    ASSERT_TRUE(result);
    EXPECT_EQ(result->request_id, accepted.request_id);
    EXPECT_EQ(result->status, robot_common::ControllerSwitchStatus::kSucceeded) << result->message;
  };

  // The waist cannot be stopped while the pass-through controller is using it.
  const auto rejected = task.switch_controllers({ {}, { "waist_controller" } });
  EXPECT_EQ(rejected.request_id, 0u);
  EXPECT_NE(rejected.message.find(lower), std::string::npos);
  ASSERT_NO_FATAL_FAILURE(switch_and_check({ {}, { lower } }));
  ASSERT_NO_FATAL_FAILURE(switch_and_check({ {}, { "waist_controller" } }));
  ASSERT_NO_FATAL_FAILURE(switch_and_check({ { lower, "waist_controller" }, {} }));
  EXPECT_EQ(task.switch_controllers({ {}, { "waist_controller" } }).request_id, 0u);

  auto previous = task;
  manager.shutdown_control();
  ASSERT_TRUE(manager.initialize_control());
  ASSERT_NO_FATAL_FAILURE(switch_and_check({ { lower }, {} }));
  EXPECT_EQ(previous.switch_controllers({ {}, { lower } }).request_id, 0u);
  EXPECT_FALSE(previous.switch_result(1));
}

TEST_F(ControlInitializationTest, SwitchControllersTreeReleasesAndRestoresG1PassThrough)
{
  RobotTaskManager manager(directory / "control.yaml");
  ASSERT_TRUE(manager.initialize_control());
  auto& task = resources(manager);
  BT::BehaviorTreeFactory factory;
  auto context = std::make_shared<robot_meta_task::TaskContext>();
  robot_meta_task::register_switch_controllers(factory, task, context);
  robot_meta_task::TaskRunner runner(factory, directory / "switch_controllers.xml", context);
  const auto period = std::chrono::milliseconds(10);
  ASSERT_EQ(runner.tick(period), robot_meta_task::TaskStatus::kRunning);
  EXPECT_EQ(runner.current_stage(), "release");
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while(runner.status() == robot_meta_task::TaskStatus::kRunning && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(period);
    runner.tick(period);
  }
  EXPECT_EQ(runner.status(), robot_meta_task::TaskStatus::kSucceeded) << runner.error();
  EXPECT_EQ(runner.current_stage(), "restore");
  EXPECT_EQ(task.switch_controllers({ {}, { "waist_controller" } }).request_id, 0u);
  EXPECT_TRUE(controller(manager).running());
}

TEST_F(ControlInitializationTest, MissingHardwareLeavesModelAvailableAndChannelsDisconnected)
{
  RobotTaskManager manager(directory / "curobo.yaml");
  ASSERT_TRUE(manager.config().hardware.plugin.empty());
  EXPECT_FALSE(manager.initialize_control());
  expect_disconnected(manager);
  EXPECT_EQ(manager.model().dof(), 43u);
  manager.shutdown_control();
}

TEST_F(ControlInitializationTest, CancellationDuringFinalTickWinsBeforeCommit)
{
  RobotTaskManager manager(directory / "control.yaml");
  ASSERT_TRUE(manager.initialize_control());
  check_final_tick_cancellation(manager);
}

TEST_F(ControlInitializationTest, TaskThreadStartsAndStopsIndependentlyOfControl)
{
  RobotTaskManager manager(directory / "control.yaml");
  EXPECT_FALSE(manager.start());
  manager.stop();
  expect_task_stopped(manager);

  ASSERT_TRUE(manager.initialize_control());
  expect_task_stopped(manager);
  ASSERT_TRUE(manager.start());
  EXPECT_TRUE(manager.running());
  EXPECT_FALSE(manager.start());
  manager.stop();
  manager.stop();
  expect_task_stopped(manager);
  EXPECT_TRUE(controller(manager).running());
  ASSERT_NO_FATAL_FAILURE(check_channels(resources(manager)));

  ASSERT_TRUE(manager.start());
  manager.shutdown_control();
  expect_task_stopped(manager);
  expect_disconnected(manager);
  EXPECT_FALSE(manager.start());
}

TEST_F(ControlInitializationTest, TaskThreadExitsWhenControlStopsIndependently)
{
  RobotTaskManager manager(directory / "control.yaml");
  ASSERT_TRUE(manager.initialize_control());
  ASSERT_TRUE(manager.start());
  // Simulate losing the control loop without requesting a task stop.
  controller(manager).stop();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while(manager.running() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_FALSE(manager.running());
  EXPECT_FALSE(manager.start());
  ASSERT_TRUE(manager.initialize_control());
  expect_task_stopped(manager);
  ASSERT_TRUE(manager.start());
  // Destruction must join the task thread before releasing its control resources.
}
}  // namespace robot_task_manager
