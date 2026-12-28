#pragma once

#include <robot_meta_task/joint_motion.hpp>

#include <map>
#include <string>

namespace robot_meta_task
{
// Each task owns only the groups it claims. Keys are logical names from robot_groups.yaml.
struct TaskResources
{
  std::map<std::string, JointMotion> joint_motion;
};
}  // namespace robot_meta_task
