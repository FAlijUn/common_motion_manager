#pragma once

#include <robot_kinematics_interface/kinematics.hpp>
#include <array>

namespace robot_solver_interface
{
// Coplanar contacts. Limits are in Link_Base axes, measured from its origin.
struct CentroidalConfig
{
  bool enabled{ false };
  Eigen::Vector2d support_min{ Eigen::Vector2d::Zero() }, support_max{ Eigen::Vector2d::Zero() };
  double margin{ 0. };
  double min_normal_force_ratio{ .1 };  // Fraction of static weight.
};

CentroidalConfig whole_body_tracking_centroidal_config();

struct CentroidalState
{
  double mass{ 0. };
  Eigen::Vector3d com{ Eigen::Vector3d::Zero() };
  Eigen::Isometry3d root_T_base{ Eigen::Isometry3d::Identity() };
  // Root axes, linear then angular about the instantaneous CoM. Momentum includes passive motion.
  Eigen::Vector<double, 6> momentum{ Eigen::Vector<double, 6>::Zero() }, bias{ Eigen::Vector<double, 6>::Zero() };
  // h_dot = matrix * active_acceleration + bias, assuming zero passive coordinate acceleration.
  // Columns use the WBC velocity convention, including body-frame base translation.
  Eigen::Matrix<double, 6, Eigen::Dynamic> matrix;
};

// One preallocated URDF tree per WBC workspace. No parsing or scene access during evaluation.
class CentroidalDynamics
{
public:
  CentroidalDynamics(const robot_kinematics_interface::KinematicsInterface& kin, const std::string& urdf_xml,
                     std::array<Eigen::Index, 3> base_indices, const CentroidalConfig& config);
  ~CentroidalDynamics();
  CentroidalDynamics(const CentroidalDynamics&) = delete;
  CentroidalDynamics& operator=(const CentroidalDynamics&) = delete;

  void evaluate(const Eigen::VectorXd& q, const Eigen::VectorXd& dq);
  const CentroidalState& state() const
  {
    return state_;
  }
  const CentroidalConfig& config() const
  {
    return config_;
  }

private:
  struct Body;
  std::vector<Body> bodies_;
  Eigen::Index base_{ -1 }, full_size_;
  std::array<Eigen::Index, 3> base_indices_;
  CentroidalConfig config_;
  CentroidalState state_;
};
}  // namespace robot_solver_interface
