#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/curobo/curobo_wbc_ik_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <stdexcept>
#include <string>

namespace robot_solver_interface
{
bool WbcCommandReference::valid() const
{
  return std::isfinite(max_joint_lead) && max_joint_lead > 0. && std::isfinite(tracking_error_stop) &&
         tracking_error_stop > max_joint_lead && std::isfinite(max_gap_s) && max_gap_s > 0.;
}

WbcCommandReference whole_body_tracking_command_reference()
{
  const auto path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                    "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
  const auto root = YAML::LoadFile(path)["whole_body_tracking"];
  const auto config = root["command_reference"];
  WbcCommandReference result;
  if(!config)
  {
    return result;
  }
  result.enabled = config["enabled"].as<bool>();
  result.max_joint_lead = config["max_joint_lead"].as<double>(result.max_joint_lead);
  result.tracking_error_stop = config["tracking_error_stop"].as<double>(result.tracking_error_stop);
  result.max_gap_s = config["max_gap_s"].as<double>(result.max_gap_s);
  if(!result.valid())
  {
    throw std::invalid_argument("Invalid whole_body_tracking.command_reference limits");
  }
  return result;
}

std::unique_ptr<MobileManipulatorWbcIkSolver> make_mobile_manipulator_wbc_ik_solver(std::string_view backend,
                                                                                    std::string_view strategy)
{
  if(backend == "moveit")
  {
    return moveit::make_mobile_manipulator_wbc_ik_solver(strategy);
  }
  if(backend == "curobo")
  {
    return curobo::make_mobile_manipulator_wbc_ik_solver(strategy);
  }
  throw std::invalid_argument("Unknown WBC backend '" + std::string(backend) + "'. Expected moveit or curobo");
}
}  // namespace robot_solver_interface
