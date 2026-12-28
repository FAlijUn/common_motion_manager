#pragma once
#include <robot_scene_manager_interface/scene_manager.hpp>
#include <stdexcept>
#include <type_traits>

namespace robot_scene_manager_interface::detail
{
inline void validate_pose(const Eigen::Isometry3d& pose)
{
  if(!pose.matrix().allFinite() || !pose.linear().isUnitary(1e-8) ||
     pose.linear().determinant() < 0 || !pose.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1)))
  {
    throw std::invalid_argument("Expected a finite rigid pose");
  }
}

inline void validate(const SceneObject& object)
{
  validate_pose(object.pose);
  if(object.id.empty() || object.id == "<octomap>")
  {
    throw std::invalid_argument("Invalid object ID");
  }
  auto positive = [](double n) { return n > 0 && std::isfinite(n); };
  bool valid = std::visit([&](const auto& shape) {
    using T = std::decay_t<decltype(shape)>;
    if constexpr (std::is_same_v<T, Box>)
    {
      return shape.dimensions.allFinite() && (shape.dimensions.array() > 0).all();
    }
    else if constexpr (std::is_same_v<T, Cylinder>)
    {
      return positive(shape.radius) && positive(shape.height);
    }
    else
    {
      return positive(shape.radius);
    }
  }, object.geometry);
  if(!valid)
  {
    throw std::invalid_argument("Invalid dimensions for " + object.id);
  }
}
}  // namespace robot_scene_manager_interface::detail
