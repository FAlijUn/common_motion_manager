#include <robot_model_interface/moveit/robot_model.hpp>
#include <srdfdom/model.h>

#include <stdexcept>

namespace robot_model_interface
{
MoveItRobotModel::MoveItRobotModel(const robot_config::RobotConfig& config)
  : RobotModelInterface(config)
{
  auto srdf = std::make_shared<srdf::Model>();
  const std::string xml = "<robot name=\"" + description().robot_name + "\"><virtual_joint name=\"" +
                          base_joint + "\" type=\"" + robot_config::to_string(base_type()) + "\" parent_frame=\"" +
                          world_frame + "\" child_link=\"" + base_link() + "\"/></robot>";
  if(!srdf->initString(urdf_model(), xml))
  {
    throw std::runtime_error("Cannot create MoveIt virtual joint for " + base_link());
  }
  model_ = std::make_shared<moveit::core::RobotModel>(urdf_, srdf);
}
}  // namespace robot_model_interface
