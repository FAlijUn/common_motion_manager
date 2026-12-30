#include <robot_task_manager/task_action_server.hpp>
#include <robot_task_manager/robot_task_manager.hpp>

#include <chrono>
#include <utility>

namespace robot_task_manager
{
TaskActionServer::TaskActionServer(RobotTaskManager& manager)
  : Node("robot_task_manager",
         rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false))
  , manager_(manager)
{
  // The server and timer share the default mutually exclusive callback group. In particular,
  // canceled() can only run after the cancel callback has returned and ROS has entered CANCELING.
  server_ = rclcpp_action::create_server<robot_task_msg::action::ExecuteTask>(
      this, "robot_task_manager/execute_task",
      [this](const rclcpp_action::GoalUUID&, robot_task_msg::action::ExecuteTask::Goal::ConstSharedPtr goal) {
        if(active_goal_ || !manager_.reserve_task(std::move(goal)))
        {
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle>& handle) {
        return handle == active_goal_ && manager_.cancel_task() ? rclcpp_action::CancelResponse::ACCEPT :
                                                                  rclcpp_action::CancelResponse::REJECT;
      },
      [this](std::shared_ptr<GoalHandle> handle) {
        active_goal_ = std::move(handle);
        manager_.accept_task();
      });
  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { send_update(); });
}

void TaskActionServer::send_update()
{
  if(!active_goal_)
  {
    return;
  }
  robot_task_msg::action::ExecuteTask::Feedback::SharedPtr feedback;
  robot_task_msg::action::ExecuteTask::Result::SharedPtr result;
  manager_.take_update(feedback, result);
  if(result)
  {
    auto handle = std::move(active_goal_);
    if(result->error_code == robot_task_msg::action::ExecuteTask::Result::CANCELED && handle->is_canceling())
    {
      handle->canceled(result);
    }
    else if(result->error_code == robot_task_msg::action::ExecuteTask::Result::OK)
    {
      handle->succeed(result);
    }
    else
    {
      handle->abort(result);
    }
  }
  else if(feedback && !active_goal_->is_canceling())
  {
    active_goal_->publish_feedback(feedback);
  }
}
}  // namespace robot_task_manager
