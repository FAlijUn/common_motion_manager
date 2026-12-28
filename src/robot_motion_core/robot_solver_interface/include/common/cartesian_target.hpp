#pragma once

#include <Eigen/Geometry>
#include <optional>

namespace robot_solver_interface
{
struct CartesianTarget
{
  // Expressed in model-root axes. A missing pose selects twist-only control.
  std::optional<Eigen::Isometry3d> root_T_tcp;
  Eigen::Matrix<double, 6, 1> feedforward_twist = Eigen::Matrix<double, 6, 1>::Zero();
};
}  // namespace robot_solver_interface
