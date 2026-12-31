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
  if(config.power_on_delay != 0.0)
  {
    auto* delay = hardware->InsertNewChildElement("param");
    delay->SetAttribute("name", "power_on_delay");
    delay->SetText(config.power_on_delay);
  }
  if(!description.source_path.empty())
  {
    auto* source = hardware->InsertNewChildElement("param");
    source->SetAttribute("name", "source_path");
    source->SetText(description.source_path.c_str());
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
