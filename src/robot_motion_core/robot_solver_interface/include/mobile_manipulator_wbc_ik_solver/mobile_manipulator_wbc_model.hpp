#pragma once

#include <mobile_manipulator_wbc_ik_solver/centroidal_dynamics.hpp>

#include <array>
#include <memory>
#include <span>
#include <vector>

namespace robot_solver_interface
{
struct MobileManipulatorWbcState
{
  // Both vectors follow full_joint_names(), including passive joints and gripper openings.
  // The planar position and its derivative are expressed in the URDF root frame.
  Eigen::VectorXd q_full, dq_full;
};

struct ArmManipulability
{
  double value;  // Yoshikawa volume, product of the six singular values.
  double sigma_min;
  Eigen::VectorXd gradient;  // Derivative in the supplied chain order, zero at rank loss.
};

// One workspace per solver. The selected kinematics backend must outlive this model.
class MobileManipulatorWbcModel
{
public:
  explicit MobileManipulatorWbcModel(robot_kinematics_interface::KinematicsInterface& kinematics);

  // Configure once before evaluation. Bare models remain usable for kinematic-only callers.
  void configure_centroidal_dynamics(const std::string& urdf_xml,
                                     const CentroidalConfig& config = whole_body_tracking_centroidal_config());
  const CentroidalDynamics* centroidal_dynamics() const
  {
    require_state();
    return centroidal_.get();
  }

  // Results use active_joint_names() order. Base x/y velocity entries are body vx/vy.
  // TCP poses and twists stay in root axes. The next evaluation reuses this storage.
  std::span<const robot_kinematics_interface::FrameKinematics> evaluate(const MobileManipulatorWbcState& state,
                                                                        std::span<const double> reference = {});

  // Active columns of one serial arm, ordered from shoulder to TCP. Reuses the last evaluation.
  ArmManipulability manipulability(std::size_t frame_index, std::span<const Eigen::Index> joint_indices) const;

  bool has_base() const
  {
    return yaw_ >= 0;
  }
  // Active columns for body vx, vy and yaw rate, or -1 for a fixed base.
  std::array<Eigen::Index, 3> base_indices() const
  {
    return { xy_[0], xy_[1], yaw_ };
  }
  const auto& active_joint_names() const
  {
    return kinematics_.active_joint_names();
  }
  const auto& tool_frames() const
  {
    return kinematics_.tool_frames();
  }
  const Eigen::VectorXd& q_measured() const
  {
    require_state();
    return q_measured_;
  }
  // Linearization and integration point. Only position-controlled axes may use the command reference.
  const Eigen::VectorXd& q_active() const
  {
    require_state();
    return q_active_;
  }

  const Eigen::VectorXd& velocity() const
  {
    require_state();
    return velocity_;
  }

  // Convert a solved velocity to URDF coordinate rates before integrating q_active().
  void to_joint_rates(Eigen::Ref<Eigen::VectorXd> velocity) const;

private:
  void require_state() const;

  robot_kinematics_interface::KinematicsInterface& kinematics_;
  std::unique_ptr<CentroidalDynamics> centroidal_;
  std::array<Eigen::Index, 2> xy_;
  Eigen::Index yaw_;
  bool evaluated_{ false };
  Eigen::Matrix2d root_R_base_ = Eigen::Matrix2d::Identity();
  Eigen::VectorXd q_active_, q_measured_, seed_full_, velocity_;
  std::span<const robot_kinematics_interface::FrameKinematics> joint_frames_;
  std::vector<robot_kinematics_interface::FrameKinematics> frames_;
};
}  // namespace robot_solver_interface
