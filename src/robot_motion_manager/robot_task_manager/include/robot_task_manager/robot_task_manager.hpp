#pragma once

#include <robot_meta_task/task_resources.hpp>
#include <robot_model_interface/robot_model.hpp>
#include <robot_task_msg/action/execute_task.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>

namespace robot_controller_manager
{
class RobotControllerManager;
}

namespace robot_meta_task
{
class TaskFactory;
class TaskRunner;
}  // namespace robot_meta_task

namespace robot_task_manager
{
class RobotTaskManager
{
public:
  explicit RobotTaskManager(const std::filesystem::path& config_path = {});
  ~RobotTaskManager();

  // Call after ROS initialization. Success connects both channels, without waiting for the first state.
  bool initialize_control();
  void shutdown_control();

  // The host serializes lifecycle calls. Only running() is polled concurrently.
  bool start();
  void stop();
  bool running() const noexcept
  {
    return running_.load();
  }

  const robot_config::RobotConfig& config() const
  {
    return config_;
  }
  const robot_model_interface::RobotModelInterface& model() const
  {
    return *model_;
  }

private:
  friend class ControlInitializationTest;
  friend class TaskActionServer;

  // The action callbacks reserve the slot before accepting a goal. Only the worker ticks its tree.
  enum class TaskPhase
  {
    kIdle,
    kReserved,
    kExecuting,
    kCancelRequested,
    kFinishing
  };

  struct TaskSlot
  {
    TaskPhase phase{ TaskPhase::kIdle };
    robot_task_msg::action::ExecuteTask::Goal::ConstSharedPtr goal;
    robot_task_msg::action::ExecuteTask::Feedback::SharedPtr feedback;
    robot_task_msg::action::ExecuteTask::Result::SharedPtr result;
  };

  bool reserve_task(robot_task_msg::action::ExecuteTask::Goal::ConstSharedPtr goal);
  void accept_task();
  bool cancel_task();
  void take_update(robot_task_msg::action::ExecuteTask::Feedback::SharedPtr& feedback,
                   robot_task_msg::action::ExecuteTask::Result::SharedPtr& result);
  void finish_task(std::int32_t code, std::string message);
  void abort_task(std::int32_t code, const std::string& message);

  void run();
  void update_task(std::chrono::nanoseconds period);

  robot_config::RobotConfig config_;
  std::unique_ptr<robot_model_interface::RobotModelInterface> model_;
  std::unique_ptr<robot_controller_manager::RobotControllerManager> controller_manager_;
  robot_meta_task::TaskResources resources_;
  std::unique_ptr<robot_meta_task::TaskFactory> task_factory_;
  std::mutex task_mutex_;
  TaskSlot task_;
  std::unique_ptr<robot_meta_task::TaskRunner> runner_;
  std::chrono::steady_clock::time_point started_at_;
  std::atomic<bool> running_{ false };
  std::thread task_thread_;
};
}  // namespace robot_task_manager
