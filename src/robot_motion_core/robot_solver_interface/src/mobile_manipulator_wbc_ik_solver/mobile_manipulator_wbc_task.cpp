#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_task.hpp>
#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace robot_solver_interface
{
namespace
{
YAML::Node tracking_config()
{
  const auto path = ament_index_cpp::get_package_share_directory("robot_solver_interface") +
                    "/config/mobile_manipulator_wbc_ik_solver/whole_body_tracking.yaml";
  return YAML::LoadFile(path)["whole_body_tracking"];
}

std::size_t index_of(const std::vector<std::string>& names, std::string_view name)
{
  const auto it = std::find(names.begin(), names.end(), name);
  if(it == names.end())
  {
    throw std::invalid_argument("Missing whole-body tracking joint or frame: " + std::string(name));
  }
  return it - names.begin();
}

double read_gain(const YAML::Node& config, const char* key)
{
  const auto gain = config[key].as<double>();
  if(!std::isfinite(gain) || gain < 0.)
  {
    throw std::invalid_argument(std::string("Invalid WBC gain: ") + key);
  }
  return gain;
}

MobileManipulatorWbcTask configured_task(const YAML::Node& config, auto target)
{
  const auto weight = config["weight"].as<double>();
  const auto priority = config["priority"].as<int>();
  if(!std::isfinite(weight) || weight <= 0. || priority < 0)
  {
    throw std::invalid_argument("WBC tasks require a positive finite weight and a nonnegative priority");
  }
  return { std::move(target), weight, static_cast<std::size_t>(priority) };
}
}  // namespace

std::array<std::string, 2> whole_body_tracking_frames()
{
  const auto config = tracking_config();
  return { config["left_ee_tracking"]["frame"].as<std::string>(),
           config["right_ee_tracking"]["frame"].as<std::string>() };
}

std::vector<MobileManipulatorWbcTask>
make_whole_body_tracking_tasks(const MobileManipulatorWbcModel& model, const CartesianTarget& left,
                               const CartesianTarget& right, Eigen::Ref<const Eigen::VectorXd> q_reference,
                               std::string_view left_frame, std::string_view right_frame)
{
  const auto& joints = model.active_joint_names();
  if(q_reference.size() != static_cast<Eigen::Index>(joints.size()) || !q_reference.allFinite())
  {
    throw std::invalid_argument("Whole-body tracking requires a finite active posture");
  }

  try
  {
    const auto config = tracking_config();
    const auto left_config = config["left_ee_tracking"];
    const auto right_config = config["right_ee_tracking"];
    const auto configured_left = left_config["frame"].as<std::string>();
    const auto configured_right = right_config["frame"].as<std::string>();
    const auto left_tcp = left_frame.empty() ? configured_left : std::string(left_frame);
    const auto right_tcp = right_frame.empty() ? configured_right : std::string(right_frame);
    if(left_tcp == right_tcp)
    {
      throw std::invalid_argument("Whole-body tracking requires two distinct TCPs");
    }

    auto cartesian = [&](const YAML::Node& task, const std::string& frame, const CartesianTarget& target) {
      return configured_task(task,
                             CartesianTask{ index_of(model.tool_frames(), frame), target,
                                            read_gain(task, "position_gain"), read_gain(task, "orientation_gain") });
    };
    const auto active = [&](const std::string& name) {
      return std::find(joints.begin(), joints.end(), name) != joints.end();
    };
    const auto arm_names = config["arm_posture"]["joints"].as<std::vector<std::string>>();
    const auto waist_names = config["waist_posture"]["joints"].as<std::vector<std::string>>();
    const auto joint_prefix = [&](const char* key, const std::string& fallback) {
      const auto task = config[key];
      return task ? task["joint_prefix"].as<std::string>(fallback) : fallback;
    };
    const auto left_prefix = joint_prefix("left_manipulability", "Joint_L_");
    const auto right_prefix = joint_prefix("right_manipulability", "Joint_R_");
    const auto selected = [&](const std::string& prefix) {
      return std::any_of(joints.begin(), joints.end(), [&](const auto& name) { return name.starts_with(prefix); });
    };
    const bool use_left = selected(left_prefix);
    const bool use_right = selected(right_prefix);
    if(!use_left && !use_right)
    {
      throw std::invalid_argument("Cartesian tracking requires at least one active arm");
    }
    auto posture = [&](const YAML::Node& task, const std::vector<std::string>& names) {
      JointPostureTask target;
      target.gain = read_gain(task, "gain");
      if(names.empty())
      {
        throw std::invalid_argument("A whole-body posture task must select at least one joint");
      }
      auto& indices = target.joint_indices;
      for(const auto& name : names)
      {
        if((!use_left && name.starts_with(left_prefix)) || (!use_right && name.starts_with(right_prefix)))
        {
          continue;
        }
        const Eigen::Index index = index_of(joints, name);
        if(std::find(indices.begin(), indices.end(), index) != indices.end())
        {
          throw std::invalid_argument("Duplicate WBC posture joint: " + name);
        }
        indices.push_back(index);
      }
      target.q_reference = q_reference(indices);
      return configured_task(task, std::move(target));
    };

    std::vector<MobileManipulatorWbcTask> tasks;
    tasks.reserve(7);
    if(use_left)
    {
      tasks.push_back(cartesian(left_config, left_tcp, left));
    }
    if(use_right)
    {
      tasks.push_back(cartesian(right_config, right_tcp, right));
    }
    if(std::any_of(waist_names.begin(), waist_names.end(), active))
    {
      tasks.push_back(posture(config["waist_posture"], waist_names));
    }
    const auto& arms = tasks.emplace_back(posture(config["arm_posture"], arm_names));
    const auto regularization = config["regularization"];
    const double smoothing = regularization["smoothing_weight"].as<double>(0.);
    if(!std::isfinite(smoothing) || smoothing < 0.)
    {
      throw std::invalid_argument("Invalid WBC smoothing_weight");
    }
    tasks.push_back(configured_task(regularization, RegularizationTask{ smoothing }));

    auto add_manipulability = [&](const YAML::Node& task, const std::string& frame, const std::string& prefix) {
      if(!task || !task["enabled"].as<bool>())
      {
        return;
      }
      ManipulabilityTask target{ index_of(model.tool_frames(), frame), {}, read_gain(task, "gain") };
      for(const auto i : std::get<JointPostureTask>(arms.target).joint_indices)
      {
        if(joints[i].starts_with(prefix))
        {
          target.joint_indices.push_back(i);
        }
      }
      if(prefix.empty() || target.joint_indices.size() < 6)
      {
        throw std::invalid_argument("Invalid manipulability joint selection for " + frame);
      }
      tasks.push_back(configured_task(task, std::move(target)));
    };
    // Swapping the Cartesian targets must not pair a physical arm with the opposite TCP.
    const bool swapped = left_tcp == configured_right || right_tcp == configured_left;
    if(use_left)
    {
      add_manipulability(config["left_manipulability"], swapped ? right_tcp : left_tcp, left_prefix);
    }
    if(use_right)
    {
      add_manipulability(config["right_manipulability"], swapped ? left_tcp : right_tcp, right_prefix);
    }
    return tasks;
  }
  catch(const YAML::Exception& error)
  {
    throw std::invalid_argument(std::string("whole_body_tracking.yaml tasks: ") + error.what());
  }
}
}  // namespace robot_solver_interface
