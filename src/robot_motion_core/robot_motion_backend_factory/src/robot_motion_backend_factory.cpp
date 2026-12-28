#include "robot_motion_backend_factory/robot_motion_backend_factory.hpp"

#include <robot_motion_backend_factory/curobo/motion_backend.hpp>
#include <robot_motion_backend_factory/moveit/motion_backend.hpp>
#include <robot_model_interface/robot_model_helper/robot_model_helper.hpp>
#include <urdf/model.h>

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace robot_motion_backend_factory
{
namespace
{
std::string read_model_xml(const std::filesystem::path& path)
{
  std::ifstream file(path, std::ios::binary);
  if(!file)
  {
    throw std::runtime_error("Cannot open model file: " + path.string());
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  if(!buffer || file.bad())
  {
    throw std::runtime_error("Cannot read model XML: " + path.string());
  }
  return buffer.str();
}
}  // namespace

RobotDescription load_description(const robot_common::RobotConfig& config)
{
  auto xml = read_model_xml(config.urdf_path);
  urdf::Model model;
  if(!model.initString(xml))
  {
    throw std::runtime_error("Invalid URDF: " + config.urdf_path.string());
  }
  RobotDescription description{config.urdf_path, std::move(xml), model.getName()};
  robot_model_interface::RobotModelHelper::assemble_end_effector(
      description, robot_common::resolve_end_effector(config.end_effector));
  if(!config.srdf_path.empty())
  {
    description.srdf_xml = read_model_xml(config.srdf_path);
  }
  return description;
}

std::unique_ptr<robot_kinematics_interface::KinematicsInterface> make_cpu_kinematics(
    const RobotDescription& description, robot_kinematics_interface::KinematicsSelection selection)
{
  robot_model_interface::MoveItRobotModel model;
  model.load(description);
  return robot_kinematics_interface::make_moveit_kinematics(model, std::move(selection));
}

std::unique_ptr<MotionBackend> RobotMotionBackendFactory::load_backend(const robot_common::RobotConfig& config) const
{
  return load_backend(config, {});
}

std::unique_ptr<MotionBackend> RobotMotionBackendFactory::load_backend(
    const robot_common::RobotConfig& config, const robot_kinematics_interface::KinematicsSelection& selection) const
{
  if(config.motion_backend == "moveit")
  {
    return std::make_unique<MoveItMotionBackend>(load_description(config), selection);
  }
  if(config.motion_backend == "curobo")
  {
    return std::make_unique<CuRoboMotionBackend>(load_description(config), selection);
  }
  throw std::invalid_argument("Unknown robot.motion_backend '" + config.motion_backend +
                              "'. Expected moveit or curobo");
}

std::unique_ptr<RobotModelInterface> RobotMotionBackendFactory::create_model(
    const robot_common::RobotConfig& config) const
{
  if(config.motion_backend == "moveit")
  {
    return std::make_unique<robot_model_interface::MoveItRobotModel>();
  }
  if(config.motion_backend == "curobo")
  {
    return std::make_unique<robot_model_interface::CuRoboRobotModel>();
  }
  throw std::invalid_argument("Unknown robot.motion_backend '" + config.motion_backend +
                              "'. Expected moveit or curobo");
}

std::unique_ptr<RobotModelInterface> RobotMotionBackendFactory::load_model(
    const robot_common::RobotConfig& config) const
{
  auto description = load_description(config);
  auto model = create_model(config);
  if(!model)
  {
    throw std::runtime_error("Backend factory returned no robot model");
  }
  model->load(description);
  return model;
}
}  // namespace robot_motion_backend_factory
