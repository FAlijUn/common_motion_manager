#pragma once

#include <robot_model_interface/robot_model.hpp>

namespace robot_task_manager
{
class RobotTaskManager
{
public:
  explicit RobotTaskManager(const std::filesystem::path& config_path = {});

  const robot_config::RobotConfig& config() const { return config_; }
  const robot_model_interface::RobotModelInterface& model() const { return *model_; }

private:
  robot_config::RobotConfig config_;
  std::unique_ptr<robot_model_interface::RobotModelInterface> model_;
};
}  // namespace robot_task_manager
