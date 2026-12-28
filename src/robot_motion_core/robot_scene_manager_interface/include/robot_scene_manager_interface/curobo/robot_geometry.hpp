#pragma once
#include <robot_scene_manager_interface/scene_manager.hpp>
#include <robot_model_interface/robot_model.hpp>
#include <optional>
#include <set>

namespace robot_scene_manager_interface::detail
{
struct LinkSphere
{
  std::size_t frame;
  Eigen::Vector3d center;
  double radius;
  std::optional<std::size_t> box{};
  std::optional<std::size_t> cylinder{};  // Owning primitive for axial slice spheres.
};

struct LinkCylinder
{
  std::size_t frame;
  Eigen::Isometry3d link_T_cylinder;
  Cylinder shape;
};

struct LinkBox
{
  std::size_t frame;
  Eigen::Isometry3d link_T_box;
  Box shape;
};

struct RobotGeometry
{
  explicit RobotGeometry(const robot_model_interface::RobotDescription& description);
  std::vector<std::string> frames;
  std::vector<LinkSphere> spheres;
  std::vector<LinkCylinder> cylinders;
  std::vector<LinkBox> boxes;
  std::map<std::string, double> initial_positions;
  std::set<std::string> default_allowed;
  std::map<std::pair<std::string, std::string>, bool> allowed_pairs;
};
}  // namespace robot_scene_manager_interface::detail
