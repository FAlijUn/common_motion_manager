#include <robot_config/config_load.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace robot_config
{
namespace
{
std::filesystem::path config_path(const char* filename = "")
{
  return std::filesystem::path(ament_index_cpp::get_package_share_directory("robot_config")) / "config" / filename;
}

YAML::Node read_yaml(const std::string& file)
{
  try
  {
    return YAML::LoadFile(file);
  }
  catch(const YAML::Exception& error)
  {
    throw std::runtime_error(file + ": " + error.what());
  }
}

VirtualSupportSettings read_virtual_support(const YAML::Node& node, const std::string& file)
{
  const auto context = file + ": hardware.virtual_support";
  if(!node.IsMap())
  {
    throw std::invalid_argument(context + " must be a mapping");
  }
  VirtualSupportSettings settings;
  try
  {
    if(node["enabled"])
    {
      settings.enabled = node["enabled"].as<bool>();
    }
    if(node["body"])
    {
      settings.body = node["body"].as<std::string>("");
      if(settings.body.find_first_not_of(" \t\r\n") == std::string::npos)
      {
        throw std::invalid_argument(context + ".body must name a body");
      }
    }
    if(node["initial_lift_height"])
    {
      settings.initial_lift_height = node["initial_lift_height"].as<double>();
      if(!std::isfinite(settings.initial_lift_height) || settings.initial_lift_height < 0.0)
      {
        throw std::invalid_argument(context + ".initial_lift_height must be finite and nonnegative");
      }
    }
    const auto read_limit = [&](const char* key, std::optional<double>& limit) {
      if(const auto value = node[key])
      {
        limit = value.as<double>();
        if(!std::isfinite(*limit) || *limit <= 0.0)
        {
          throw std::invalid_argument(context + "." + key + " must be finite and positive");
        }
      }
    };
    read_limit("max_lift_speed", settings.max_lift_speed);
    read_limit("max_force", settings.max_force);
    read_limit("max_torque", settings.max_torque);
  }
  catch(const YAML::Exception& error)
  {
    throw std::invalid_argument(context + ": " + error.what());
  }
  return settings;
}

HardwareConfig read_hardware(const YAML::Node& hardware, const std::string& file)
{
  if(!hardware.IsMap())
  {
    throw std::invalid_argument(file + ": expected a hardware mapping");
  }
  const auto plugin = hardware["plugin"];
  if(!plugin || !plugin.IsScalar() || plugin.Scalar().find_first_not_of(" \t\r\n") == std::string::npos)
  {
    throw std::invalid_argument(file + ": expected a nonempty hardware.plugin");
  }
  HardwareConfig config{plugin.Scalar()};
  if(const auto timeout = hardware["write_timeout"])
  {
    const double seconds = timeout.as<double>(0.0);
    if(!std::isfinite(seconds) || seconds <= 0.0)
    {
      throw std::invalid_argument(file + ": hardware.write_timeout must be finite and positive");
    }
    config.write_timeout = seconds;
  }
  if(const auto frames = hardware["imu_frames"])
  {
    if(!frames.IsSequence())
    {
      throw std::invalid_argument(file + ": hardware.imu_frames must be a list of URDF link names");
    }
    std::unordered_set<std::string> seen;
    for(const auto& frame : frames)
    {
      if(!frame.IsScalar() || frame.Scalar().empty() || frame.Scalar().find_first_of(" \t\r\n") != std::string::npos)
      {
        throw std::invalid_argument(file + ": invalid link name in hardware.imu_frames");
      }
      if(!seen.insert(frame.Scalar()).second)
      {
        throw std::invalid_argument(file + ": duplicate IMU frame: " + frame.Scalar());
      }
      config.imu_frames.push_back(frame.Scalar());
    }
  }
  if(const auto rate = hardware["imu_rate"])
  {
    config.imu_rate = rate.as<double>(0.0);
    if(!std::isfinite(config.imu_rate) || config.imu_rate <= 0.0)
    {
      throw std::invalid_argument(file + ": hardware.imu_rate must be finite and positive");
    }
  }
  if(const auto delay = hardware["power_on_delay"])
  {
    config.power_on_delay = delay.as<double>(-1.0);
    if(!std::isfinite(config.power_on_delay) || config.power_on_delay < 0.0)
    {
      throw std::invalid_argument(file + ": hardware.power_on_delay must be finite and nonnegative");
    }
  }
  if(const auto support = hardware["virtual_support"])
  {
    config.virtual_support = read_virtual_support(support, file);
  }
  return config;
}

void read_trajectory(const YAML::Node& settings, const std::string& context, ControllerConfig& config)
{
  if(const auto mode = settings["control_mode"])
  {
    const auto name = mode.as<std::string>("");
    if(name == "direct")
    {
      config.control_mode = robot_common::ControlMode::kDirect;
    }
    else if(name == "ruckig")
    {
      config.control_mode = robot_common::ControlMode::kRuckig;
    }
    else if(name == "jtc")
    {
      config.control_mode = robot_common::ControlMode::kJtc;
    }
    else
    {
      throw std::invalid_argument(context + ".control_mode must be direct, ruckig or jtc");
    }
  }

  const auto trajectory = settings["trajectory"];
  if(!trajectory)
  {
    return;
  }
  if(!trajectory.IsMap())
  {
    throw std::invalid_argument(context + ".trajectory must be a mapping");
  }
  const auto positive = [&](const YAML::Node& node, const char* key) {
    const double value = node.as<double>(std::numeric_limits<double>::quiet_NaN());
    if(!std::isfinite(value) || value <= 0)
    {
      throw std::invalid_argument(context + ".trajectory." + key + " must contain positive finite values");
    }
    return value;
  };
  const auto read_limits = [&](const char* key, std::vector<double>& values) {
    const auto node = trajectory[key];
    if(!node)
    {
      return;
    }
    if(node.IsScalar())
    {
      values.assign(config.joints.size(), positive(node, key));
      return;
    }
    if(!node.IsSequence() || node.size() != config.joints.size())
    {
      throw std::invalid_argument(context + ".trajectory." + key + " requires one value per joint or a scalar");
    }
    values.resize(node.size());
    for(std::size_t i = 0; i < node.size(); ++i)
    {
      values[i] = positive(node[i], key);
    }
  };
  if(trajectory["duration"]) config.trajectory.duration = positive(trajectory["duration"], "duration");
  read_limits("max_velocity", config.trajectory.max_velocity);
  read_limits("max_acceleration", config.trajectory.max_acceleration);
  read_limits("max_jerk", config.trajectory.max_jerk);
}
}  // namespace

RobotConfig ConfigLoad::load_robot_config()
{
  return load_robot_config(config_path("robot_config.yaml"));
}

RobotConfig ConfigLoad::load_robot_config(const std::filesystem::path& path)
{
  const auto file = path.string();
  const auto document = read_yaml(file);
  if(!document.IsMap() || !document["robot"] || !document["robot"].IsMap())
  {
    throw std::invalid_argument(file + ": expected a robot mapping");
  }
  const auto robot = document["robot"];
  const auto read_name = [&](const char* key, const std::string& fallback = "") {
    const auto value = robot[key];
    if(value && value.IsScalar() && value.Scalar().find_first_not_of(" \t\r\n") != std::string::npos)
    {
      return value.Scalar();
    }
    if(!fallback.empty() && (!value || value.IsNull() || value.IsScalar()))
    {
      return fallback;
    }
    throw std::invalid_argument(file + ": expected a nonempty name for robot." + key);
  };

  RobotConfig config;
  config.motion_backend = read_name("motion_backend");
  if(config.motion_backend != "moveit" && config.motion_backend != "curobo")
  {
    throw std::invalid_argument(file + ": robot.motion_backend must be moveit or curobo");
  }
  config.robot_body = read_name("robot_body");
  config.end_effector = read_name("end_effector", config.end_effector);
  if(robot["base_type"])
  {
    const auto type = read_name("base_type");
    if(type == "fixed")
    {
      config.base_type = BaseType::kFixed;
    }
    else if(type == "floating")
    {
      config.base_type = BaseType::kFloating;
    }
    else
    {
      throw std::invalid_argument(file + ": robot.base_type must be fixed or floating");
    }
  }
  if(const auto hardware = document["hardware"])
  {
    config.hardware = read_hardware(hardware, file);
    if(config.hardware.virtual_support.enabled && config.base_type != BaseType::kFloating)
    {
      throw std::invalid_argument(file + ": hardware.virtual_support requires robot.base_type: floating");
    }
  }
  if(const auto manager = document["controller_manager"])
  {
    if(!manager.IsMap())
    {
      throw std::invalid_argument(file + ": expected a controller_manager mapping");
    }
    try
    {
      if(const auto rate = manager["update_rate"])
      {
        config.controller_manager.update_rate = rate.as<double>();
      }
      if(const auto priority = manager["thread_priority"])
      {
        config.controller_manager.thread_priority = priority.as<int>();
      }
    }
    catch(const YAML::BadConversion& error)
    {
      throw std::invalid_argument(file + ": controller_manager: " + error.what());
    }
  }
  if(const auto manager = document["task_manager"])
  {
    if(!manager.IsMap())
    {
      throw std::invalid_argument(file + ": expected a task_manager mapping");
    }
    if(const auto rate = manager["update_rate"])
    {
      const double value = rate.as<double>(std::numeric_limits<double>::quiet_NaN());
      if(!std::isfinite(value) || value <= 0)
      {
        throw std::invalid_argument(file + ": task_manager.update_rate must be a positive finite number");
      }
      config.task_manager.update_rate = value;
    }
  }
  return config;
}

std::filesystem::path ConfigLoad::body_config_directory(const std::string& robot_body)
{
  const std::filesystem::path body(robot_body);
  if(body.empty() || body.has_parent_path() || body == "." || body == "..")
  {
    throw std::invalid_argument("Invalid robot.robot_body: " + robot_body);
  }
  return config_path() / body;
}

RobotGroups ConfigLoad::load_robot_groups()
{
  return load_robot_groups(body_config_directory(load_robot_config().robot_body) / "robot_groups.yaml");
}

RobotGroups ConfigLoad::load_robot_groups(const std::filesystem::path& path)
{
  const auto file = path.string();
  const auto document = read_yaml(file);
  if(!document.IsMap() || !document["groups"].IsMap() || document["groups"].size() == 0)
  {
    throw std::invalid_argument(file + ": expected a nonempty groups mapping");
  }
  RobotGroups result;
  std::unordered_set<std::string> controllers;
  for(const auto& entry : document["groups"])
  {
    const auto name = entry.first.as<std::string>("");
    const auto group = entry.second;
    if(name.empty() || name.find_first_of("/ \t\r\n") != std::string::npos || !group.IsMap())
    {
      throw std::invalid_argument(file + ": invalid joint group: " + name);
    }
    const auto controller = group["controller"].as<std::string>("");
    const auto plugin = group["plugin"];
    if(!plugin || !plugin.IsScalar() || plugin.Scalar().empty() ||
       plugin.Scalar().find_first_of(" \t\r\n") != std::string::npos)
    {
      throw std::invalid_argument(file + ": expected a plugin name for groups." + name + ".plugin");
    }
    const auto read_flag = [&](const char* key) {
      bool value = false;
      if(const auto node = group[key]; node && !YAML::convert<bool>::decode(node, value))
      {
        throw std::invalid_argument(file + ": invalid " + key + " flag for " + name);
      }
      return value;
    };
    const RobotGroup settings{controller, plugin.Scalar(), read_flag("optional"), read_flag("activate_on_start")};
    if(controller.empty() || controller == "defaults" || controller.find_first_of("/ \t\r\n") != std::string::npos ||
       !controllers.insert(controller).second || !result.groups.emplace(name, settings).second)
    {
      throw std::invalid_argument(file + ": invalid or duplicate controller/group: " + name);
    }
  }
  if(const auto passthrough = document["passthrough_controllers"])
  {
    if(!passthrough.IsMap())
    {
      throw std::invalid_argument(file + ": expected a passthrough_controllers mapping");
    }
    std::unordered_set<std::string> routed;
    for(const auto& entry : passthrough)
    {
      const auto name = entry.first.as<std::string>("");
      const auto node = entry.second;
      if(name.empty() || name.find_first_of("/ \t\r\n") != std::string::npos || controllers.count(name) ||
         !node.IsMap() || !node["plugin"] || !node["plugin"].IsScalar() || node["plugin"].Scalar().empty() ||
         node["plugin"].Scalar().find_first_of(" \t\r\n") != std::string::npos ||
         !node["controllers"] || !node["controllers"].IsSequence() || node["controllers"].size() == 0)
      {
        throw std::invalid_argument(file + ": invalid passthrough controller: " + name);
      }
      PassThroughConfig config{node["plugin"].Scalar(), {}};
      for(const auto& target : node["controllers"])
      {
        const auto controller = target.as<std::string>("");
        if(!controllers.count(controller) || !routed.insert(controller).second)
        {
          throw std::invalid_argument(file + ": unknown or duplicate passthrough target: " + controller);
        }
        config.controllers.push_back(controller);
      }
      if(!result.passthrough_controllers.emplace(name, std::move(config)).second)
      {
        throw std::invalid_argument(file + ": duplicate passthrough controller: " + name);
      }
    }
  }
  return result;
}

ControllerConfig ConfigLoad::load_controller_config(const std::string& controller_name)
{
  const auto directory = body_config_directory(load_robot_config().robot_body);
  return load_controller_config(controller_name, directory / "joint_command_controller_config.yaml");
}

ControllerConfig ConfigLoad::load_controller_config(const std::string& controller_name, const std::filesystem::path& path)
{
  const auto file = path.string();
  const auto document = read_yaml(file);
  const auto context = file + ": " + controller_name;
  if(!document.IsMap() || controller_name.empty() || controller_name == "defaults" ||
     !document[controller_name] || !document[controller_name].IsMap())
  {
    throw std::invalid_argument(context + ": expected a controller mapping");
  }

  const auto controller = document[controller_name];
  const auto joints = controller["joints"];
  if(!joints || !joints.IsSequence() || joints.size() == 0)
  {
    throw std::invalid_argument(context + ".joints must be a nonempty sequence");
  }

  ControllerConfig config;
  std::unordered_set<std::string> names;
  for(const auto& joint : joints)
  {
    if(!joint.IsScalar() || joint.Scalar().empty() || joint.Scalar().find_first_of("/ \t\r\n") != std::string::npos ||
       !names.insert(joint.Scalar()).second)
    {
      throw std::invalid_argument(context + ".joints contains an invalid or duplicate joint name");
    }
    config.joints.push_back(joint.Scalar());
  }

  const auto read_settings = [&](const YAML::Node& settings, const std::string& section) {
    if(!settings.IsMap())
    {
      throw std::invalid_argument(file + ": expected a mapping for " + section);
    }
    const auto read = [&](const char* key, double& target) {
      const auto value = settings[key];
      if(!value) return;
      const double number = value.as<double>(std::numeric_limits<double>::quiet_NaN());
      if(!std::isfinite(number) || number < 0)
      {
        throw std::invalid_argument(file + ": " + section + "." + key + " must be finite and nonnegative");
      }
      target = number;
    };
    read_trajectory(settings, file + ": " + section, config);
    read("command_timeout", config.command_timeout);
    read("ramp_duration", config.ramp_duration);
    read("max_position", config.max_position);
    read("max_velocity", config.max_velocity);
    read("max_effort", config.max_effort);
    read("max_kp", config.max_kp);
    read("max_kd", config.max_kd);
    if(config.command_timeout <= 0)
    {
      throw std::invalid_argument(file + ": " + section + ".command_timeout must be positive");
    }
  };
  if(document["defaults"]) read_settings(document["defaults"], "defaults");
  read_settings(controller, controller_name);
  const auto& trajectory = config.trajectory;
  if(config.control_mode == robot_common::ControlMode::kJtc && trajectory.duration <= 0)
  {
    throw std::invalid_argument(context + ": default jtc mode requires trajectory.duration");
  }
  const bool needs_limits = config.control_mode == robot_common::ControlMode::kRuckig || trajectory.has_ruckig_limits();
  if(needs_limits && config.max_velocity <= 0)
  {
    throw std::invalid_argument(context + ": ruckig requires a positive group max_velocity");
  }
  if(needs_limits &&
     (trajectory.max_velocity.empty() || trajectory.max_acceleration.empty() || trajectory.max_jerk.empty()))
  {
    throw std::invalid_argument(context + ": ruckig requires trajectory.max_velocity, max_acceleration and max_jerk");
  }
  return config;
}
}  // namespace robot_config
