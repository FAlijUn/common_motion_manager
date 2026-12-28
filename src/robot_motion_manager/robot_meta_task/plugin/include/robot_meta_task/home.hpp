#pragma once

#include <robot_meta_task/joint_motion.hpp>
#include <robot_meta_task/task_runner.hpp>
#include <urdf/model.h>

#include <map>

namespace robot_meta_task
{
struct HomePose
{
  std::map<std::string, JointGroupTarget> groups;
  std::map<std::string, std::vector<std::string>> stages;
  double position_tolerance{};
  double velocity_tolerance{};
  std::chrono::nanoseconds settle_time{};
  std::chrono::nanoseconds timeout{};
};

std::filesystem::path home_pose_path(const std::string& robot_body);

// An empty file selects the body configured in robot_config.yaml.
HomePose load_home_pose(const urdf::Model& model, const std::filesystem::path& file = {});

std::unique_ptr<TaskRunner> make_home_task(hardware_interface::ResourceManager& hardware, const urdf::Model& model,
                                           const std::filesystem::path& file = {},
                                           const std::filesystem::path& tree_file = {});
}  // namespace robot_meta_task
