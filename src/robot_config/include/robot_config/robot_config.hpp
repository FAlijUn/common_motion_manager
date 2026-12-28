#pragma once

#include <map>
#include <string>

namespace robot_config
{
enum class BaseType
{
  kFixed,
  kFloating
};

constexpr const char* to_string(BaseType type)
{
  return type == BaseType::kFloating ? "floating" : "fixed";
}

struct RobotGroup
{
  std::string controller;
  bool optional{false};
};

struct RobotGroups
{
  std::map<std::string, RobotGroup> groups;
};

struct RobotConfig
{
  std::string motion_backend;
  std::string robot_body;
  std::string end_effector{"none"};
  BaseType base_type{BaseType::kFloating};
};
}  // namespace robot_config
