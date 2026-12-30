#pragma once

#include <rclcpp/node.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <robot_task_msg/action/execute_task.hpp>

namespace robot_task_manager
{
class RobotTaskManager;

// The host keeps the manager alive until this node leaves the executor.
class TaskActionServer final : public rclcpp::Node
{
public:
  explicit TaskActionServer(RobotTaskManager& manager);

private:
  typedef rclcpp_action::ServerGoalHandle<robot_task_msg::action::ExecuteTask> GoalHandle;

  void send_update();

  RobotTaskManager& manager_;
  std::shared_ptr<GoalHandle> active_goal_;
  rclcpp_action::Server<robot_task_msg::action::ExecuteTask>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace robot_task_manager
