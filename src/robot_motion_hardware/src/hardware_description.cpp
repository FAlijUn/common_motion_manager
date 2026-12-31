#include <robot_motion_hardware/hardware_description.hpp>
#include <robot_motion_hardware/hardware_error.hpp>
#include <robot_motion_hardware/joint_command.hpp>

#include <tinyxml2.h>

namespace robot_motion_hardware
{
std::string generate_hardware_description(const robot_model_interface::RobotModelInterface& robot,
                                          const robot_config::HardwareConfig& config)
{
  // Keep the full pluginlib name for loading and use its class name for lifecycle calls.
  const auto separator = config.plugin.find_last_of("/:");
  const auto component_name = config.plugin.substr(separator == std::string::npos ? 0 : separator + 1);
  if(component_name.find_first_not_of(" \t\r\n") == std::string::npos)
  {
    throw_config_error("Expected a nonempty hardware.plugin class name");
  }
  const auto description = robot.world_description();
  tinyxml2::XMLDocument document;
  if(document.Parse(description.urdf_xml.c_str()) != tinyxml2::XML_SUCCESS || !document.FirstChildElement("robot"))
  {
    throw_config_error("Invalid world URDF");
  }
  auto* root = document.FirstChildElement("robot");
  if(root->FirstChildElement("ros2_control"))
  {
    throw_config_error("Expected a robot description without existing hardware");
  }
  auto* system = root->InsertNewChildElement("ros2_control");
  system->SetAttribute("name", component_name.c_str());
  system->SetAttribute("type", "system");
  auto* hardware = system->InsertNewChildElement("hardware");
  hardware->InsertNewChildElement("plugin")->SetText(config.plugin.c_str());
  const auto parameter = [hardware](const char* name, auto value) {
    auto* param = hardware->InsertNewChildElement("param");
    param->SetAttribute("name", name);
    param->SetText(value);
  };
  if(config.write_timeout)
  {
    parameter("write_timeout", *config.write_timeout);
  }
  if(config.power_on_delay != 0.0)
  {
    parameter("power_on_delay", config.power_on_delay);
  }
  const auto& support = config.virtual_support;
  if(support.enabled)
  {
    if(!robot.is_floating_base())
    {
      throw_config_error("Virtual support requires a floating base");
    }
    parameter("virtual_support.enabled", "true");
    parameter("virtual_support.body", support.body.c_str());
    parameter("virtual_support.initial_lift_height", support.initial_lift_height);
    if(support.max_lift_speed)
    {
      parameter("virtual_support.max_lift_speed", *support.max_lift_speed);
    }
    if(support.max_force)
    {
      parameter("virtual_support.max_force", *support.max_force);
    }
    if(support.max_torque)
    {
      parameter("virtual_support.max_torque", *support.max_torque);
    }
  }
  // ResourceManager passes the assembled URDF and hardware parameters to the plugin.
  if(!config.imu_frames.empty())
  {
    std::string frames;
    for(const auto& name : config.imu_frames)
    {
      if(!frames.empty())
      {
        frames += ' ';
      }
      frames += name;
    }
    parameter("imu_frames", frames.c_str());
    parameter("imu_rate", config.imu_rate);
  }
  if(!description.source_path.empty())
  {
    parameter("source_path", description.source_path.c_str());
  }

  for(const auto& name : robot.actuated_joint_names())
  {
    auto* element = system->InsertNewChildElement("joint");
    element->SetAttribute("name", name.c_str());
    for(const auto& field : kCommandFields)
    {
      element->InsertNewChildElement("command_interface")->SetAttribute("name", field.name);
    }
    for(const char* state : {"position", "velocity", "effort"})
    {
      element->InsertNewChildElement("state_interface")->SetAttribute("name", state);
    }
  }
  tinyxml2::XMLPrinter xml;
  document.Print(&xml);
  return xml.CStr();
}
}  // namespace robot_motion_hardware
