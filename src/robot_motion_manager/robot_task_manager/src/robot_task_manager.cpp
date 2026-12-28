#include <robot_task_manager/robot_task_manager.hpp>
#include <robot_config/config_load.hpp>

namespace robot_task_manager
{
RobotTaskManager::RobotTaskManager(const std::filesystem::path& config_path)
  : config_(config_path.empty() ? robot_config::ConfigLoad::load_robot_config() : robot_config::ConfigLoad::load_robot_config(config_path)),
    model_(robot_model_interface::RobotModelFactory::create(config_))
{
}
}  // namespace robot_task_manager
