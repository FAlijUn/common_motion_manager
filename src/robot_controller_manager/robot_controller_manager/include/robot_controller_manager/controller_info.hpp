#pragma once

#include <controller_interface/controller_interface_base.hpp>

#include <memory>
#include <string>
#include <vector>

namespace robot_controller_manager
{
struct ControllerInfo
{
  std::string name;
  std::string plugin;
  std::shared_ptr<controller_interface::ControllerInterfaceBase> controller{};

  // Resolved names in loan order. The controller owns the handles until release_interfaces().
  std::vector<std::string> command_interfaces{};
  std::vector<std::string> state_interfaces{};
  // Registered references persist across stop/start, independently of hardware loans.
  std::vector<std::string> reference_interfaces{};

  // Downstream joint controllers served by this pass-through instance.
  std::vector<std::string> forwarded_controllers{};

  // Joint target layout for controllers accepting task commands.
  std::vector<std::string> target_joints{};
  double command_timeout{};
  bool supports_ruckig{};
  double jtc_duration{};

  bool has_assigned_interfaces() const noexcept
  {
    return !command_interfaces.empty() || !state_interfaces.empty();
  }
};
}  // namespace robot_controller_manager
