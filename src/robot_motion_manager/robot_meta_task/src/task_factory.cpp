#include <robot_meta_task/task_factory.hpp>

#include <stdexcept>
#include <utility>

namespace robot_meta_task
{
void TaskFactory::register_task(const std::string& name, Creator creator)
{
  if(name.find_first_not_of(" \t\r\n") == std::string::npos || !creator)
  {
    throw std::invalid_argument("Task registration requires a name and a creator");
  }
  if(!creators_.try_emplace(name, std::move(creator)).second)
  {
    throw std::invalid_argument("Task already registered: " + name);
  }
}

bool TaskFactory::has_task(const std::string& name) const
{
  return creators_.contains(name);
}

std::unique_ptr<TaskRunner> TaskFactory::create(const std::string& name, const std::string& parameters,
                                                TaskResources& resources) const
{
  const auto entry = creators_.find(name);
  if(entry == creators_.end())
  {
    throw std::invalid_argument("Unknown task: " + name);
  }
  nlohmann::json input;
  try
  {
    input = parameters.empty() ? nlohmann::json::object() : nlohmann::json::parse(parameters);
  }
  catch(const nlohmann::json::exception& error)
  {
    throw std::invalid_argument("Invalid JSON for task " + name + ": " + error.what());
  }
  if(!input.is_object())
  {
    throw std::invalid_argument("Expected a JSON object for task " + name);
  }
  auto runner = entry->second(input, resources);
  if(!runner)
  {
    throw std::runtime_error("Task creator returned no runner: " + name);
  }
  return runner;
}
}  // namespace robot_meta_task
