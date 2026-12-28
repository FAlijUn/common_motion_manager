#include <robot_model_interface/curobo/robot_model.hpp>
#include <robot_model_interface/moveit/robot_model.hpp>

#include <stdexcept>

namespace robot_model_interface
{
std::unique_ptr<RobotModelInterface> RobotModelFactory::create(const robot_config::RobotConfig& config)
{
  if(config.motion_backend == "moveit")
  {
    return std::make_unique<MoveItRobotModel>(config);
  }
  if(config.motion_backend == "curobo")
  {
    return std::make_unique<CuRoboRobotModel>(config);
  }
  throw std::invalid_argument("Unknown robot.motion_backend: " + config.motion_backend);
}
}  // namespace robot_model_interface
