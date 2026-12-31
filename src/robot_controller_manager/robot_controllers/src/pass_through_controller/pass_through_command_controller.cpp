#include <robot_controllers/pass_through_controller/pass_through_command_controller.hpp>

#include <pluginlib/class_list_macros.hpp>
#include <robot_motion_hardware/joint_command.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robot_controllers
{
controller_interface::CallbackReturn PassThroughCommandController::on_init()
{
  return controller_interface::CallbackReturn::SUCCESS;
}

void PassThroughCommandController::connect_motion_targets(std::shared_ptr<const robot_common::MotionTargetReader> reader,
                                                          const std::vector<std::string>& controllers)
{
  if(!reader || controllers.empty() || !command_interfaces_.empty())
  {
    throw std::invalid_argument("Pass-through requires a reader and downstream controllers before assignment");
  }
  const auto& layout = reader->layout();
  std::vector<Route> routes;
  std::vector<std::string> names;
  for(const auto& name : controllers)
  {
    const auto group =
        std::find_if(layout.begin(), layout.end(), [&](const auto& value) { return value.controller == name; });
    if(group == layout.end() || group->joints.empty())
    {
      throw std::invalid_argument("Missing pass-through target layout for " + name);
    }
    routes.push_back({ static_cast<std::size_t>(group - layout.begin()), names.size(), group->joints.size() });
    for(const auto& joint : group->joints)
    {
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        names.push_back(name + "/" + joint.name + "/" + field.name);
      }
    }
    names.push_back(name + "/control_mode");
    names.push_back(name + "/minimum_duration");
  }
  reader_ = std::move(reader);
  routes_ = std::move(routes);
  command_names_ = std::move(names);
}

controller_interface::InterfaceConfiguration PassThroughCommandController::command_interface_configuration() const
{
  return { controller_interface::interface_configuration_type::INDIVIDUAL, command_names_ };
}

controller_interface::InterfaceConfiguration PassThroughCommandController::state_interface_configuration() const
{
  return { controller_interface::interface_configuration_type::NONE, {} };
}

controller_interface::CallbackReturn PassThroughCommandController::on_activate(const rclcpp_lifecycle::State&)
{
  if(!reader_ || routes_.empty() || !state_interfaces_.empty() ||
     !std::equal(command_names_.begin(), command_names_.end(), command_interfaces_.begin(), command_interfaces_.end(),
                 [](const auto& name, const auto& handle) { return name == handle.get_name(); }))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Missing target reader or incorrect pass-through interfaces");
    return controller_interface::CallbackReturn::FAILURE;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PassThroughCommandController::on_deactivate(const rclcpp_lifecycle::State&)
{
  // Keep the binding for rollback. The manager returns all command loans after deactivation.
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type PassThroughCommandController::update(const rclcpp::Time&, const rclcpp::Duration&)
{
  for(const auto& route : routes_)
  {
    const auto* target = reader_->current_target(route.group_index);
    if(!target)
    {
      continue;  // Do not refresh a downstream watchdog with an old command.
    }
    if(target->joints.size() != route.joint_count)
    {
      return controller_interface::return_type::ERROR;
    }
    auto index = route.command_offset;
    for(const auto& joint : target->joints)
    {
      const robot_motion_hardware::JointCommand command{ joint.position, joint.velocity, joint.effort, joint.kp,
                                                         joint.kd };
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        command_interfaces_[index++].set_value(command.*field.value);
      }
    }
    // JointCommandController consumes and clears each frame. Omitted mode selects its YAML default.
    if(target->control_mode)
    {
      command_interfaces_[index].set_value(static_cast<double>(*target->control_mode));
    }
    command_interfaces_[index + 1].set_value(target->minimum_duration);
  }
  return controller_interface::return_type::OK;
}
}  // namespace robot_controllers

PLUGINLIB_EXPORT_CLASS(robot_controllers::PassThroughCommandController, controller_interface::ControllerInterface)
