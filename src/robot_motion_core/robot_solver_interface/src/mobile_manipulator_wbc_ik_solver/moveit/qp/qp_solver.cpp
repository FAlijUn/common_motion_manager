#include <mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.hpp>
#include <mobile_manipulator_wbc_ik_solver/moveit/qp/proxqp_solver.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>

namespace robot_solver_interface::moveit
{
QpSolverFactory make_qp_solver_factory(const std::filesystem::path& config_path)
{
  auto path = config_path.string();
  if(path.empty())
  {
    path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
           "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
  }
  try
  {
    const auto solver = YAML::LoadFile(path)["whole_body_tracking"]["qp_solver"];
    const auto type = solver["type"].as<std::string>();
    if(type == "proxqp")
    {
      const auto options = solver[type];
      const ProxQpSolver::Settings settings{ options["eps_abs"].as<double>(), options["eps_rel"].as<double>(),
                                             options["max_iter"].as<int>(), options["warm_start"].as<bool>(),
                                             options["verbose"].as<bool>() };
      return [settings]() { return std::make_unique<ProxQpSolver>(settings); };
    }
    throw std::invalid_argument("Unknown WBC QP solver '" + type + "' in " + path);
  }
  catch(const YAML::Exception& error)
  {
    throw std::invalid_argument(path + " (whole_body_tracking.qp_solver): " + error.what());
  }
}

std::unique_ptr<QpSolver> make_qp_solver(const std::filesystem::path& config_path)
{
  return make_qp_solver_factory(config_path)();
}
}  // namespace robot_solver_interface::moveit
