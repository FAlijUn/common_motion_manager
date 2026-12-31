#pragma once

#include <robot_meta_task/joint_motion.hpp>
#include <robot_meta_task/task_runner.hpp>
#include <urdf/model.h>

#include <map>

namespace robot_meta_task
{
class TaskFactory;

struct HomeStage
{
  std::vector<std::string> groups;
  std::chrono::nanoseconds minimum_duration{};
};

struct HomePose
{
  robot_common::ControlMode control_mode{robot_common::ControlMode::kRuckig};
  std::map<std::string, JointGroupTarget> groups;
  // Joint controller instance -> pass-through instance from the same robot_groups.yaml.
  std::map<std::string, std::string> passthrough_by_controller;
  std::map<std::string, HomeStage> stages;
  double position_tolerance{};
  double velocity_tolerance{};
  std::chrono::nanoseconds settle_time{};
  std::chrono::nanoseconds timeout{};
};

std::filesystem::path home_pose_path(const std::string& robot_body);

// An empty file selects the body configured in robot_config.yaml.
HomePose load_home_pose(const urdf::Model& model, const std::filesystem::path& file = {});

// Snapshot the configured pose and available groups for this model.
void register_home_task(TaskFactory& factory, const urdf::Model& model);

// The host owns resources for the lifetime of the tree and publishes once after each tick.
std::unique_ptr<TaskRunner> make_home_task(TaskResources& resources, const urdf::Model& model,
                                           const std::filesystem::path& file = {},
                                           const std::filesystem::path& tree_file = {});
}  // namespace robot_meta_task
