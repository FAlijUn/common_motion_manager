#include <robot_model_interface/robot_model.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tinyxml2.h>

#include <stdexcept>
#include <string_view>

namespace robot_model_interface
{
namespace
{
namespace fs = std::filesystem;
using ament_index_cpp::get_package_share_directory;

tinyxml2::XMLElement& read_robot(tinyxml2::XMLDocument& document, const fs::path& path)
{
  if(document.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS)
  {
    throw std::runtime_error("Cannot read " + path.string() + ": " + document.ErrorStr());
  }
  auto* robot = document.FirstChildElement("robot");
  if(!robot)
  {
    throw std::runtime_error("Missing <robot> in " + path.string());
  }
  return *robot;
}

void attach_hand(tinyxml2::XMLElement& body, const fs::path& path)
{
  tinyxml2::XMLDocument document;
  auto& hand = read_robot(document, path);
  tinyxml2::XMLPrinter xml;
  hand.Accept(&xml);
  urdf::Model tool;
  if(!tool.initString(xml.CStr()))
  {
    throw std::runtime_error("Invalid hand URDF: " + path.string());
  }

  // The tool root is a placeholder for the body's wrist, not a second wrist.
  const auto& wrist = tool.getRoot()->name;
  auto* mount = body.FirstChildElement("link");
  while(mount && !mount->Attribute("name", wrist.c_str()))
  {
    mount = mount->NextSiblingElement("link");
  }
  if(!mount)
  {
    throw std::runtime_error("Missing mounting link " + wrist + " for " + path.string());
  }
  for(auto* element = hand.FirstChildElement(); element; element = element->NextSiblingElement())
  {
    if(std::string_view(element->Name()) == "link" && element->Attribute("name", wrist.c_str()))
    {
      continue;
    }
    body.InsertEndChild(element->DeepClone(body.GetDocument()));
  }
}
}  // namespace

RobotModelInterface::RobotModelInterface(const robot_config::RobotConfig& config)
  : urdf_(std::make_shared<urdf::Model>()), base_type_(config.base_type)
{
  if(config.robot_body != "unitree_g1")
  {
    throw std::invalid_argument("Unknown robot.robot_body: " + config.robot_body);
  }
  description_.source_path = fs::path(get_package_share_directory("robot_description")) /
                             "urdf/unitree_g1/urdf/g1_29dof_rev_1_0.urdf";
  tinyxml2::XMLDocument document;
  auto& body = read_robot(document, description_.source_path);
  const auto& tool = config.end_effector;
  if(!tool.empty() && tool != "none")
  {
    if(tool != "unitree_g1" && tool != "unitree_g1_rubber")
    {
      throw std::invalid_argument("Unsupported robot.end_effector '" + tool + "' for " + config.robot_body);
    }
    const auto directory = fs::path(get_package_share_directory("robot_tools")) / "model/unitree_g1/urdf";
    const auto suffix = tool == "unitree_g1" ? "_dexterous_hand.urdf" : "_rubber_hand.urdf";
    for(const std::string side : {"left", "right"})
    {
      attach_hand(body, directory / ("g1_" + side + suffix));
    }
  }

  tinyxml2::XMLPrinter xml;
  document.Print(&xml);
  description_.urdf_xml = xml.CStr();
  if(!urdf_->initString(description_.urdf_xml))
  {
    throw std::runtime_error("Invalid assembled URDF for " + config.robot_body + " with " + tool);
  }
  description_.robot_name = urdf_->getName();
  actuated_joint_names_.reserve(urdf_->joints_.size());
  for(const auto& [name, joint] : urdf_->joints_)
  {
    if(!joint->mimic && (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS ||
                         joint->type == urdf::Joint::PRISMATIC))
    {
      actuated_joint_names_.push_back(name);
    }
  }
}

RobotDescription RobotModelInterface::world_description() const
{
  tinyxml2::XMLDocument document;
  if(document.Parse(description_.urdf_xml.c_str()) != tinyxml2::XML_SUCCESS)
  {
    throw std::runtime_error("Cannot parse assembled URDF for " + description_.robot_name);
  }
  auto* robot = document.FirstChildElement("robot");
  robot->InsertNewChildElement("link")->SetAttribute("name", world_frame);
  auto* joint = robot->InsertNewChildElement("joint");
  joint->SetAttribute("name", base_joint);
  joint->SetAttribute("type", robot_config::to_string(base_type()));
  joint->InsertNewChildElement("parent")->SetAttribute("link", world_frame);
  joint->InsertNewChildElement("child")->SetAttribute("link", base_link().c_str());
  tinyxml2::XMLPrinter xml;
  document.Print(&xml);
  return {description_.source_path, xml.CStr(), description_.robot_name};
}
}  // namespace robot_model_interface
