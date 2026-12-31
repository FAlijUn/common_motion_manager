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
  std::string plugin;
  bool optional{false};
  bool activate_on_start{false};
};

struct RobotGroups
{
  std::map<std::string, RobotGroup> groups;
};

struct ControllerManagerConfig
{
  double update_rate{500.0};
  int thread_priority{0};
};

struct TaskManagerConfig
{
  double update_rate{100.0};
};

struct HardwareConfig
{
  std::string plugin;
  double power_on_delay{0.0};  // Seconds of passive simulation before activation.
};

struct RobotConfig
{
  std::string motion_backend;
  std::string robot_body;
  std::string end_effector{"none"};
  BaseType base_type{BaseType::kFloating};
  ControllerManagerConfig controller_manager{};
  HardwareConfig hardware{};
  TaskManagerConfig task_manager{};
};
}  // namespace robot_config
