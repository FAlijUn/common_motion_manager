#pragma once

#include <behaviortree_cpp/bt_factory.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <string>

namespace robot_meta_task
{
enum class TaskStatus
{
  kReady,
  kRunning,
  kSucceeded,
  kFailed,
  kCanceled
};

struct TaskContext
{
  std::chrono::nanoseconds period{};
  std::string current_stage;
  std::string failure_reason;
};

class TaskRunner
{
public:
  TaskRunner(BT::BehaviorTreeFactory& factory, const std::filesystem::path& tree_file,
             std::shared_ptr<TaskContext> context = std::make_shared<TaskContext>());

  // Only cancel() and status() may be called from another thread.
  TaskStatus tick(std::chrono::nanoseconds period);
  void cancel() noexcept
  {
    cancel_requested_.store(true);
  }
  TaskStatus status() const noexcept
  {
    return status_.load();
  }
  const std::string& error() const noexcept
  {
    return error_;
  }
  const std::string& current_stage() const noexcept
  {
    return context_->current_stage;
  }

private:
  TaskStatus halt(TaskStatus outcome);

  std::shared_ptr<TaskContext> context_;
  BT::Tree tree_;
  std::atomic<TaskStatus> status_{ TaskStatus::kReady };
  std::atomic<bool> cancel_requested_{ false };
  std::string error_;
};
}  // namespace robot_meta_task
