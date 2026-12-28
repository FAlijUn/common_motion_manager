#include <robot_motion_group/motion_group.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace robot_motion_group
{
MotionGroup load_group(const std::string& name)
{
  const auto file = ament_index_cpp::get_package_share_directory("robot_config") + "/config/control_groups.yaml";
  const auto groups = YAML::LoadFile(file)["groups"];
  if(!groups.IsMap())
  {
    throw std::invalid_argument(file + ": expected groups map");
  }
  const auto group = groups[name];
  if(!group.IsDefined())
  {
    throw std::invalid_argument(file + ": unknown motion group '" + name + "'");
  }
  const auto parts = group["parts"];
  if(!parts.IsSequence() || parts.size() == 0)
  {
    throw std::invalid_argument(file + ": expected nonempty parts for group " + name);
  }
  MotionGroup result{name, {}};
  for(const auto& part : parts)
  {
    const auto value = part.as<std::string>();
    if(value.empty() || !result.parts.insert(value).second)
    {
      throw std::invalid_argument(file + ": empty or duplicate part in group " + name);
    }
  }
  return result;
}
}  // namespace robot_motion_group
