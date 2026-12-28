#pragma once

#include <Eigen/Geometry>

#include <span>
#include <string>
#include <vector>

namespace robot_kinematics_interface
{
struct KinematicsSelection
{
  // Empty means all independent joints, or all leaf links, respectively.
  std::vector<std::string> active_joints;
  std::vector<std::string> tool_frames;
};

struct FrameKinematics
{
  Eigen::Isometry3d root_T_tcp;
  // TCP origin velocity in URDF root axes, [vx, vy, vz, wx, wy, wz].
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian;
};

class KinematicsInterface
{
public:
  virtual ~KinematicsInterface() = default;
  const auto& full_joint_names() const { return joints_; }
  const auto& active_joint_names() const { return selection_.active_joints; }
  // For each active Jacobian column, its index in the full position vector.
  const auto& active_indices() const { return active_indices_; }
  const auto& tool_frames() const { return selection_.tool_frames; }

  // q_full follows full_joint_names(). Each Jacobian follows active_joint_names().
  // Results follow tool_frames() and are reused on the next call. One caller at a time.
  std::span<const FrameKinematics> evaluate(Eigen::Ref<const Eigen::VectorXd> q_full);

protected:
  KinematicsInterface(std::vector<std::string> joints, std::vector<std::string> default_frames,
                      KinematicsSelection selection);

private:
  virtual void compute(Eigen::Ref<const Eigen::VectorXd> q, std::span<FrameKinematics> out) = 0;
  std::vector<std::string> joints_;
  KinematicsSelection selection_;
  std::vector<Eigen::Index> active_indices_;
  std::vector<FrameKinematics> frames_;
};
}  // namespace robot_kinematics_interface
