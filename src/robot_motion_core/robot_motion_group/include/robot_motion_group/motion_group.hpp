#pragma once

#include <set>
#include <string>

namespace robot_motion_group
{
struct MotionGroup
{
  std::string name;
  std::set<std::string> parts;
};

MotionGroup load_group(const std::string& name);
}  // namespace robot_motion_group
