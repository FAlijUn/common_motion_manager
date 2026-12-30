#include <robot_task_manager/robot_task_manager.hpp>
#include <robot_task_manager/task_action_server.hpp>

#include <gtest/gtest.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/utilities.hpp>

#include <chrono>
#include <set>
#include <thread>

namespace
{
class TaskActionTest : public testing::Test
{
protected:
  typedef robot_task_msg::action::ExecuteTask Action;
  typedef rclcpp_action::ClientGoalHandle<Action> Handle;

  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    server = std::make_shared<robot_task_manager::TaskActionServer>(manager);
    node = std::make_shared<rclcpp::Node>("task_action_test");
    client = rclcpp_action::create_client<Action>(node, "/robot_task_manager/execute_task");
    executor.add_node(server);
    executor.add_node(node);
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(3)));
    ASSERT_TRUE(manager.initialize_control());
    ASSERT_TRUE(manager.start());
  }

  void TearDown() override
  {
    manager.shutdown_control();
  }

  std::shared_ptr<Handle> send(const std::string& name, const std::string& parameters = "")
  {
    Action::Goal goal;
    goal.task_name = name;
    goal.parameters = parameters;
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.feedback_callback = [this](std::shared_ptr<Handle>, Action::Feedback::ConstSharedPtr feedback) {
      EXPECT_GT(feedback->elapsed_time, 0);
      EXPECT_FALSE(feedback->feedback.empty());
      stages.insert(feedback->current_stage);
    };
    auto future = client->async_send_goal(goal, options);
    if(executor.spin_until_future_complete(future, std::chrono::seconds(3)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      ADD_FAILURE() << "No action response";
      return nullptr;
    }
    return future.get();
  }

  void expect_result(const std::shared_ptr<Handle>& handle, rclcpp_action::ResultCode code, std::int32_t error)
  {
    auto future = client->async_get_result(handle);
    ASSERT_EQ(executor.spin_until_future_complete(future, std::chrono::seconds(12)), rclcpp::FutureReturnCode::SUCCESS);
    const auto result = future.get();
    ASSERT_TRUE(result.result);
    EXPECT_EQ(result.code, code) << result.result->message;
    EXPECT_EQ(result.result->error_code, error) << result.result->message;
    EXPECT_FALSE(result.result->message.empty());
    EXPECT_EQ(result.goal_id, handle->get_goal_id());
    if(code == rclcpp_action::ResultCode::SUCCEEDED)
    {
      EXPECT_EQ(result.result->result, "upper_body");
    }
  }

  robot_task_manager::RobotTaskManager manager{ std::filesystem::path(__FILE__).parent_path() / "control.yaml" };
  std::set<std::string> stages;
  std::shared_ptr<robot_task_manager::TaskActionServer> server;
  rclcpp::Node::SharedPtr node;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(TaskActionTest, HomePublishesStageFeedbackAndCompletes)
{
  auto handle = send("home");
  ASSERT_TRUE(handle);
  expect_result(handle, rclcpp_action::ResultCode::SUCCEEDED, Action::Result::OK);
  EXPECT_TRUE(stages.contains("lower_body"));
  EXPECT_TRUE(stages.contains("upper_body"));
}

TEST_F(TaskActionTest, RejectsConcurrentGoalsAndCancelsOnlyTheActiveGoal)
{
  EXPECT_FALSE(send("unknown"));
  auto handle = send("home");
  ASSERT_TRUE(handle);
  EXPECT_FALSE(send("home"));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while(stages.empty() && std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_FALSE(stages.empty());
  auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(2)), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(cancel.get()->goals_canceling.size(), 1u);
  expect_result(handle, rclcpp_action::ResultCode::CANCELED, Action::Result::CANCELED);

  auto invalid = send("home", "{");
  ASSERT_TRUE(invalid);
  expect_result(invalid, rclcpp_action::ResultCode::ABORTED, Action::Result::INVALID_PARAMETERS);

  auto retry = send("home", R"({"groups":["left_arm"]})");
  ASSERT_TRUE(retry);
  manager.stop();
  expect_result(retry, rclcpp_action::ResultCode::ABORTED, Action::Result::CONTROL_STOPPED);
  EXPECT_FALSE(send("home"));
}

TEST_F(TaskActionTest, ImmediateCancellationAndRestart)
{
  auto handle = send("home");
  ASSERT_TRUE(handle);
  auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(2)), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(cancel.get()->goals_canceling.size(), 1u);
  expect_result(handle, rclcpp_action::ResultCode::CANCELED, Action::Result::CANCELED);
  manager.stop();
  ASSERT_TRUE(manager.start());
  auto retry = send("home", R"({"groups":["unknown"]})");
  ASSERT_TRUE(retry);
  expect_result(retry, rclcpp_action::ResultCode::ABORTED, Action::Result::INVALID_PARAMETERS);
}
}  // namespace
