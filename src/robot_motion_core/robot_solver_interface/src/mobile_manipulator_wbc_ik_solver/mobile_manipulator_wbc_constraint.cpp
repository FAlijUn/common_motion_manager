#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_constraint.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <urdf/model.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace robot_solver_interface
{
namespace
{
void check_keys(const YAML::Node& map, const std::string& name)
{
  if(!map.IsMap())
  {
    throw std::invalid_argument("Expected a WBC limits map for " + name);
  }
  std::set<std::string> keys;
  for(const auto& entry : map)
  {
    const auto key = entry.first.as<std::string>();
    if(!keys.insert(key).second)
    {
      throw std::invalid_argument("Duplicate WBC limit: " + name + "." + key);
    }
  }
}
}  // namespace

CentroidalConfig whole_body_tracking_centroidal_config()
{
  const auto path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                    "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
  const auto node = YAML::LoadFile(path)["whole_body_tracking"]["constraints"]["centroidal"];
  CentroidalConfig config;
  if(!node)
  {
    return config;
  }
  check_keys(node, "centroidal");
  config.enabled = node["enabled"].as<bool>();
  if(config.enabled)
  {
    const auto x = node["support_x"].as<std::array<double, 2>>();
    const auto y = node["support_y"].as<std::array<double, 2>>();
    config.support_min << x[0], y[0];
    config.support_max << x[1], y[1];
    config.margin = node["margin"].as<double>();
    config.min_normal_force_ratio = node["min_normal_force_ratio"].as<double>();
  }
  return config;
}

JointLimits make_whole_body_tracking_limits(const MobileManipulatorWbcModel& model, const std::string& urdf_xml)
{
  urdf::Model robot;
  if(!robot.initString(urdf_xml))
  {
    throw std::invalid_argument("Invalid whole-body tracking URDF");
  }
  const auto& names = model.active_joint_names();
  const auto [x, y, yaw] = model.base_indices();
  const Eigen::Index n = names.size();
  JointLimits bounds;
  bounds.q_min.resize(n);
  bounds.q_max.resize(n);
  bounds.dq_max.resize(n);
  bounds.ddq_max.resize(n);
  bounds.command_margin = Eigen::VectorXd::Zero(n);
  try
  {
    const auto path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                      "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
    const auto config = YAML::LoadFile(path)["whole_body_tracking"]["constraints"];
    check_keys(config, "constraints");
    const auto joints = config["joints"];
    check_keys(joints, "joints");
    if(model.has_base())
    {
      check_keys(config["base"], "base");
    }

    for(Eigen::Index i = 0; i < n; ++i)
    {
      const auto& name = names[i];
      const auto joint = robot.getJoint(name);
      const bool base = i == x || i == y || i == yaw;
      const auto expected =
          i == yaw ? urdf::Joint::CONTINUOUS : (i == x || i == y ? urdf::Joint::PRISMATIC : urdf::Joint::REVOLUTE);
      if(!joint || joint->mimic || joint->type != expected || (i != yaw && !joint->limits))
      {
        throw std::invalid_argument("Missing or incompatible WBC joint: " + name);
      }

      const auto axis = i == x ? "vx" : (i == y ? "vy" : "wz");
      const auto entry = base ? config["base"][axis] : joints[name];
      check_keys(entry, name);
      const double velocity = entry["max_velocity"].as<double>();
      const double acceleration = entry["max_acceleration"].as<double>();
      if(!std::isfinite(velocity) || velocity <= 0. || !std::isfinite(acceleration) || acceleration <= 0.)
      {
        throw std::invalid_argument("Invalid WBC velocity or acceleration limit for " + name);
      }
      const double model_velocity = joint->limits ? joint->limits->velocity : 0.;
      if(!std::isfinite(model_velocity) || model_velocity < 0.)
      {
        throw std::invalid_argument("Invalid URDF velocity limit for " + name);
      }
      // H01 uses zero for unspecified URDF velocities, as in differential IK.
      bounds.dq_max[i] = model_velocity > 0. ? std::min(velocity, model_velocity) : velocity;
      bounds.ddq_max[i] = acceleration;
      if(i == yaw)
      {
        bounds.q_min[i] = -std::numeric_limits<double>::infinity();
        bounds.q_max[i] = std::numeric_limits<double>::infinity();
        continue;
      }
      bounds.q_min[i] = joint->limits->lower;
      bounds.q_max[i] = joint->limits->upper;
      const double margin = base ? 0. : entry["command_margin"].as<double>();
      if(!std::isfinite(bounds.q_min[i]) || !std::isfinite(bounds.q_max[i]) || !std::isfinite(margin) || margin < 0. ||
         2. * margin >= bounds.q_max[i] - bounds.q_min[i])
      {
        throw std::invalid_argument("Invalid WBC position limits or command margin for " + name);
      }
      bounds.command_margin[i] = margin;
    }
  }
  catch(const YAML::Exception& error)
  {
    throw std::invalid_argument(std::string("whole_body_tracking.yaml constraints: ") + error.what());
  }
  bounds.dq_min = -bounds.dq_max;
  bounds.ddq_min = -bounds.ddq_max;
  return bounds;
}
}  // namespace robot_solver_interface
