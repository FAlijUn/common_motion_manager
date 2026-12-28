#include "hardware_interface/resource_manager.hpp"

#include <hardware_interface/component_parser.hpp>
#include <tinyxml2.h>
#include <stdexcept>
#include <utility>

namespace hardware_interface
{
namespace
{
constexpr char mock_plugin[] = "robot_motion_mock/MockSystem";

void add_mock_joints(tinyxml2::XMLElement& robot)
{
  auto* system = robot.InsertNewChildElement("ros2_control");
  system->SetAttribute("name", "MockSystem");
  system->SetAttribute("type", "system");
  system->InsertNewChildElement("hardware")->InsertNewChildElement("plugin")->SetText(mock_plugin);
  auto append = [&](tinyxml2::XMLElement* joint) {
    if (joint->FirstChildElement("mimic")) return;
    if (!joint->Attribute("type", "revolute") && !joint->Attribute("type", "continuous") &&
        !joint->Attribute("type", "prismatic")) return;
    const char* name = joint->Attribute("name");
    if (!name || !*name) throw std::invalid_argument("Unnamed movable joint in mock hardware description");
    auto* simulated = system->InsertNewChildElement("joint");
    simulated->SetAttribute("name", name);
    auto* command = simulated->InsertNewChildElement("command_interface");
    const char* interface = joint->Attribute("mock_command_interface");
    command->SetAttribute("name", interface ? interface : "position");
    const auto* limit = joint->FirstChildElement("limit");
    if (limit && command->Attribute("name", "velocity")) {
      if (limit->Attribute("velocity")) {
        double speed;
        if (limit->QueryDoubleAttribute("velocity", &speed) != tinyxml2::XML_SUCCESS || speed < 0.)
          throw std::invalid_argument(std::string("Invalid velocity limit for ") + name);
        auto* lower = command->InsertNewChildElement("param");
        lower->SetAttribute("name", "min");
        lower->SetText(-speed);
        auto* upper = command->InsertNewChildElement("param");
        upper->SetAttribute("name", "max");
        upper->SetText(speed);
      }
    } else if (limit && !joint->Attribute("type", "continuous")) {
      for (const auto& [attribute, parameter] : {std::pair{"lower", "min"}, std::pair{"upper", "max"}}) {
        if (const char* value = limit->Attribute(attribute)) {
          auto* bound = command->InsertNewChildElement("param");
          bound->SetAttribute("name", parameter);
          bound->SetText(value);
        }
      }
    }
    for (const char* state : {"position", "velocity"})
      simulated->InsertNewChildElement("state_interface")->SetAttribute("name", state);
  };
  for (const auto* tag : {"joint", "mock_joint"}) {
    for (auto* joint = robot.FirstChildElement(tag); joint; joint = joint->NextSiblingElement(tag)) append(joint);
  }
  if (!system->FirstChildElement("joint")) throw std::invalid_argument("No movable joints for mock hardware");
}
}  // namespace

std::string ResourceManager::hardware_description(const std::string& model_xml, std::string_view backend)
{
  if (backend == "real") {
    // The driver owns its bus configuration, component types and joint interfaces.
    for (const auto& component : hardware_interface::parse_control_resources_from_urdf(model_xml)) {
      if (component.hardware_class_type == mock_plugin)
        throw std::invalid_argument("hardware_backend real selects a mock plugin on " + component.name);
    }
    return model_xml;
  }
  if (backend != "mock") throw std::invalid_argument("Unknown hardware backend: " + std::string(backend));

  tinyxml2::XMLDocument doc;
  if (doc.Parse(model_xml.c_str()) != tinyxml2::XML_SUCCESS || !doc.FirstChildElement("robot"))
    throw std::invalid_argument("Invalid model XML for mock hardware");
  auto* robot = doc.FirstChildElement("robot");
  auto* component = robot->FirstChildElement("ros2_control");
  if (!component) {
    add_mock_joints(*robot);
  } else {
    for (; component; component = component->NextSiblingElement("ros2_control")) {
      auto* hardware = component->FirstChildElement("hardware");
      auto* plugin = hardware ? hardware->FirstChildElement("plugin") : nullptr;
      if (!component->Attribute("type", "system") || !plugin)
        throw std::invalid_argument("MockSystem expects a ros2_control system with a hardware plugin");
      plugin->SetText(mock_plugin);
    }
  }
  tinyxml2::XMLPrinter xml;
  doc.Print(&xml);
  return xml.CStr();
}
}  // namespace hardware_interface
