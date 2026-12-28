#pragma once

#include <robot_config/controller_config.hpp>
#include <robot_config/robot_config.hpp>

#include <filesystem>
#include <string>

namespace robot_config
{
class ConfigLoad
{
public:
  static RobotConfig load_robot_config();
  static RobotConfig load_robot_config(const std::filesystem::path& path);

  static std::filesystem::path body_config_directory(const std::string& robot_body);
  static RobotGroups load_robot_groups();
  static RobotGroups load_robot_groups(const std::filesystem::path& path);

  static ControllerConfig load_controller_config(const std::string& controller_name);
  static ControllerConfig load_controller_config(const std::string& controller_name, const std::filesystem::path& path);
};
}  // namespace robot_config
