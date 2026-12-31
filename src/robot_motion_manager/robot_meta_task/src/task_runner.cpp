#include <robot_meta_task/task_runner.hpp>

#include <stdexcept>
#include <utility>

namespace robot_meta_task
{
TaskRunner::TaskRunner(BT::BehaviorTreeFactory& factory, const std::filesystem::path& tree_file,
                       std::shared_ptr<TaskContext> context)
  : context_(std::move(context)), tree_(factory.createTreeFromFile(tree_file))
{
  if(!context_)
  {
    throw std::invalid_argument("Missing task context");
  }
}

TaskStatus TaskRunner::tick(std::chrono::nanoseconds period)
{
  const auto previous = status();
  if(previous != TaskStatus::kReady && previous != TaskStatus::kRunning)
  {
    return previous;
  }
  if(cancel_requested_.load())
  {
    return halt(TaskStatus::kCanceled);
  }
  if(period.count() <= 0)
  {
    error_ = "Task tick requires a positive control period";
    return halt(TaskStatus::kFailed);
  }
  context_->period = period;
  context_->failure_reason.clear();
  try
  {
    const auto result = tree_.tickExactlyOnce();
    if(result == BT::NodeStatus::RUNNING)
    {
      return status_ = TaskStatus::kRunning;
    }
    if(result == BT::NodeStatus::SUCCESS)
    {
      return status_ = TaskStatus::kSucceeded;
    }
    error_ = context_->failure_reason.empty() ? "Task tree did not complete successfully" : context_->failure_reason;
  }
  catch(const std::exception& error)
  {
    error_ = error.what();
  }
  return halt(TaskStatus::kFailed);
}

TaskStatus TaskRunner::halt(TaskStatus outcome)
{
  try
  {
    tree_.haltTree();
  }
  catch(const std::exception& error)
  {
    error_ = error.what();
    outcome = TaskStatus::kFailed;
  }
  return status_ = outcome;
}
}  // namespace robot_meta_task
