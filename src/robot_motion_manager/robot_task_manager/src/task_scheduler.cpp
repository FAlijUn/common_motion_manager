#include <robot_task_manager/robot_task_manager.hpp>

#include <rclcpp/logging.hpp>
#include <robot_meta_task/task_factory.hpp>

#include <stdexcept>
#include <utility>

namespace robot_task_manager
{
bool RobotTaskManager::reserve_task(robot_task_msg::action::ExecuteTask::Goal::ConstSharedPtr goal)
{
  std::lock_guard lock(task_mutex_);
  if(!running() || task_.goal || !task_factory_->has_task(goal->task_name))
  {
    return false;
  }
  task_.phase = TaskPhase::kReserved;
  task_.goal = std::move(goal);
  return true;
}

void RobotTaskManager::accept_task()
{
  std::lock_guard lock(task_mutex_);
  if(task_.phase == TaskPhase::kReserved)
  {
    task_.phase = TaskPhase::kExecuting;
  }
}

bool RobotTaskManager::cancel_task()
{
  std::lock_guard lock(task_mutex_);
  if(task_.phase != TaskPhase::kExecuting)
  {
    return false;
  }
  task_.phase = TaskPhase::kCancelRequested;
  return true;
}

void RobotTaskManager::take_update(robot_task_msg::action::ExecuteTask::Feedback::SharedPtr& feedback,
                                   robot_task_msg::action::ExecuteTask::Result::SharedPtr& result)
{
  std::lock_guard lock(task_mutex_);
  feedback = std::move(task_.feedback);
  result = std::move(task_.result);
  if(result)
  {
    task_ = {};
  }
}

void RobotTaskManager::finish_task(std::int32_t code, std::string message)
{
  auto result = std::make_shared<robot_task_msg::action::ExecuteTask::Result>();
  if(runner_)
  {
    result->result = runner_->current_stage();
    runner_.reset();
  }
  resources_.clear_motion_targets();
  result->error_code = code;
  result->message = std::move(message);
  std::lock_guard lock(task_mutex_);
  task_.phase = TaskPhase::kFinishing;
  task_.feedback.reset();
  task_.result = std::move(result);
}

void RobotTaskManager::abort_task(std::int32_t code, const std::string& message)
{
  {
    std::lock_guard lock(task_mutex_);
    if(!task_.goal || task_.result)
    {
      return;
    }
    task_.phase = TaskPhase::kFinishing;
  }
  // Run the halt callbacks on the task thread while the control channels are still connected.
  resources_.clear_motion_targets();
  if(runner_ && runner_->status() == robot_meta_task::TaskStatus::kRunning)
  {
    try
    {
      runner_->cancel();
      runner_->tick(std::chrono::nanoseconds::zero());
      if(resources_.has_motion_targets() && !resources_.publish())
      {
        RCLCPP_ERROR(rclcpp::get_logger("robot_task_manager"), "Failed to publish task cleanup commands");
      }
    }
    catch(const std::exception& error)
    {
      RCLCPP_ERROR(rclcpp::get_logger("robot_task_manager"), "Task cleanup failed: %s", error.what());
    }
    catch(...)
    {
      RCLCPP_ERROR(rclcpp::get_logger("robot_task_manager"), "Unknown task cleanup exception");
    }
  }
  finish_task(code, message);
}

void RobotTaskManager::update_task(std::chrono::nanoseconds period)
{
  robot_task_msg::action::ExecuteTask::Goal::ConstSharedPtr goal;
  bool cancel;
  {
    std::lock_guard lock(task_mutex_);
    if(task_.phase != TaskPhase::kExecuting && task_.phase != TaskPhase::kCancelRequested)
    {
      return;
    }
    goal = task_.goal;
    cancel = task_.phase == TaskPhase::kCancelRequested;
  }

  try
  {
    if(!runner_)
    {
      if(cancel)
      {
        finish_task(robot_task_msg::action::ExecuteTask::Result::CANCELED, "Canceled before execution");
        return;
      }
      started_at_ = std::chrono::steady_clock::now();
      runner_ = task_factory_->create(goal->task_name, goal->parameters, resources_);
      std::lock_guard lock(task_mutex_);
      cancel = task_.phase == TaskPhase::kCancelRequested;
    }
    if(cancel || !running())
    {
      runner_->cancel();
    }
    auto status = runner_->tick(period);
    {
      // Serialize the last tick with cancellation. No tree or hardware work under this lock.
      std::lock_guard lock(task_mutex_);
      cancel = task_.phase == TaskPhase::kCancelRequested;
      if(status != robot_meta_task::TaskStatus::kRunning || cancel || !running())
      {
        task_.phase = TaskPhase::kFinishing;
      }
    }
    if(cancel || !running())
    {
      if(status == robot_meta_task::TaskStatus::kRunning)
      {
        resources_.clear_motion_targets();
        runner_->cancel();
        status = runner_->tick(period);
      }
      else if(status == robot_meta_task::TaskStatus::kSucceeded)
      {
        // A cancel arrived inside the final tick, after the node no longer handles halt().
        resources_.zero_pending_targets();
        status = robot_meta_task::TaskStatus::kCanceled;
      }
    }
    if(resources_.has_motion_targets() && !resources_.publish())
    {
      abort_task(robot_task_msg::action::ExecuteTask::Result::PUBLISH_FAILED, "Motion target publication failed");
      return;
    }

    switch(status)
    {
      case robot_meta_task::TaskStatus::kRunning:
      {
        auto feedback = std::make_shared<robot_task_msg::action::ExecuteTask::Feedback>();
        feedback->current_stage = runner_->current_stage();
        feedback->elapsed_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at_).count();
        feedback->feedback = "Running " + goal->task_name;
        std::lock_guard lock(task_mutex_);
        task_.feedback = std::move(feedback);
        break;
      }
      case robot_meta_task::TaskStatus::kSucceeded:
        finish_task(robot_task_msg::action::ExecuteTask::Result::OK, "Task completed");
        break;
      case robot_meta_task::TaskStatus::kCanceled:
        finish_task(cancel ? robot_task_msg::action::ExecuteTask::Result::CANCELED :
                             robot_task_msg::action::ExecuteTask::Result::CONTROL_STOPPED,
                    cancel ? "Task canceled" : "Task thread stopped");
        break;
      case robot_meta_task::TaskStatus::kFailed:
        finish_task(robot_task_msg::action::ExecuteTask::Result::EXECUTION_FAILED, runner_->error());
        break;
      case robot_meta_task::TaskStatus::kReady:
        throw std::logic_error("Task did not start");
    }
  }
  catch(const std::invalid_argument& error)
  {
    abort_task(robot_task_msg::action::ExecuteTask::Result::INVALID_PARAMETERS, error.what());
  }
  catch(const std::exception& error)
  {
    abort_task(robot_task_msg::action::ExecuteTask::Result::EXECUTION_FAILED, error.what());
  }
  catch(...)
  {
    abort_task(robot_task_msg::action::ExecuteTask::Result::EXECUTION_FAILED, "Unknown task exception");
  }
}
}  // namespace robot_task_manager
