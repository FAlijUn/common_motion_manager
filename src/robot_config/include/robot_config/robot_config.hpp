#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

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

struct PassThroughConfig
{
  std::string plugin;
  std::vector<std::string> controllers;
};

struct RobotGroups
{
  std::map<std::string, RobotGroup> groups;
  std::map<std::string, PassThroughConfig> passthrough_controllers;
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

struct VirtualSupportSettings
{
  bool enabled{false};
  std::string body{"pelvis"};
  double initial_lift_height{0.0};  // Relative to the reset pose, in metres.
  // Omitted limits use the physics component's defaults.
  std::optional<double> max_lift_speed;
  std::optional<double> max_force;
  std::optional<double> max_torque;
};

struct HardwareConfig
{
  std::string plugin;
  double power_on_delay{0.0};  // Seconds of passive simulation before activation.
  VirtualSupportSettings virtual_support{};
  std::vector<std::string> imu_frames;  // Ordered URDF link names.
  double imu_rate{200.0};  // Hz
  std::optional<double> write_timeout;  // Seconds without a fresh hardware command, or the driver's default.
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
