#include <robot_mujoco_hardware/mujoco_description.hpp>
#include <robot_motion_hardware/joint_command.hpp>
#include <robot_mujoco_hardware/hardware_error.hpp>

#include <tinyxml2.h>

namespace robot_motion_hardware
{
std::string mujoco_hardware_description(const robot_model_interface::RobotModelInterface& robot)
{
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
  system->SetAttribute("name", "MujocoHardware");
  system->SetAttribute("type", "system");
  auto* hardware = system->InsertNewChildElement("hardware");
  hardware->InsertNewChildElement("plugin")->SetText("robot_motion_hardware/MujocoHardware");
  auto* source = hardware->InsertNewChildElement("param");
  source->SetAttribute("name", "source_path");
  source->SetText(description.source_path.c_str());

  for(const auto& [name, joint] : robot.urdf_model().joints_)
  {
    if(joint->mimic || (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS &&
                        joint->type != urdf::Joint::PRISMATIC))
    {
      continue;
    }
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
