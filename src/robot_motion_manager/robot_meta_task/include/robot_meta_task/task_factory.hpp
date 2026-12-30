#pragma once

#include <robot_meta_task/task_resources.hpp>
#include <robot_meta_task/task_runner.hpp>

#include <behaviortree_cpp/contrib/json.hpp>

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

namespace robot_meta_task
{
// Register creators during setup. Each create() returns a new, unstarted tree.
class TaskFactory
{
public:
  typedef std::function<std::unique_ptr<TaskRunner>(const nlohmann::json&, TaskResources&)> Creator;

  void register_task(const std::string& name, Creator creator);
  bool has_task(const std::string& name) const;

  // The JSON object is valid only during creation. Resources must outlive the runner.
  std::unique_ptr<TaskRunner> create(const std::string& name, const std::string& parameters,
                                     TaskResources& resources) const;

private:
  std::unordered_map<std::string, Creator> creators_;
};
}  // namespace robot_meta_task
