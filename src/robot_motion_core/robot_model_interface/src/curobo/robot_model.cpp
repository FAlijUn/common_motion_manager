#include <robot_model_interface/curobo/robot_model.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace robot_model_interface
{
CuRoboRobotModel::CuRoboRobotModel(const robot_config::RobotConfig& config)
  : RobotModelInterface(config), model_(curobo::robot::KinematicsParams::from_urdf(urdf_model()))
{
}

curobo::robot::KinematicsParams CuRoboRobotModel::native_model_at(const curobo::robot::Pose& world_from_base) const
{
  if(!is_floating_base())
  {
    throw std::logic_error("Cannot move a fixed cuRobo base");
  }
  const auto& q = world_from_base.quaternion;
  const Eigen::Quaternionf rotation(q[0], q[1], q[2], q[3]);
  const Eigen::Map<const Eigen::Vector3f> translation(world_from_base.position.data());
  if(!translation.allFinite() || !rotation.coeffs().allFinite() || std::abs(rotation.squaredNorm() - 1.0f) > 1e-5f)
  {
    throw std::invalid_argument("Base pose requires finite translation and a unit quaternion");
  }
  auto result = model_;
  Eigen::Map<Eigen::Matrix<float, 3, 4, Eigen::RowMajor>> root(result.fixed_transforms.front().data());
  root.leftCols<3>() = rotation.toRotationMatrix();
  root.col(3) = translation;
  return result;
}
}  // namespace robot_model_interface
