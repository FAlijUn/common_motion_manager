#include <mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.hpp>

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_solver_interface
{
MobileManipulatorWbcModel::MobileManipulatorWbcModel(robot_kinematics_interface::KinematicsInterface& kinematics)
  : kinematics_(kinematics)
{
  const auto& names = kinematics_.active_joint_names();
  const auto index = [&](const std::string& name) -> Eigen::Index {
    const auto it = std::find(names.begin(), names.end(), name);
    return it == names.end() ? -1 : it - names.begin();
  };
  xy_ = { index("Mock_Base_X"), index("Mock_Base_Y") };
  yaw_ = index("Mock_Base_Yaw");
  if((xy_[0] >= 0) != has_base() || (xy_[1] >= 0) != has_base())
  {
    throw std::invalid_argument("WBC requires all three planar base coordinates or none");
  }
  for(const auto& name : names)
  {
    if(name == "Joint_L_Gripper_Opening" || name == "Joint_R_Gripper_Opening" || name.starts_with("Joint_Wheel_") ||
       name.starts_with("Joint_Steer_") || name == "Link_Steer_RL")
    {
      throw std::invalid_argument("Passive joint in WBC IK selection: " + name);
    }
  }
  q_active_.resize(names.size());
  q_measured_.resize(names.size());
  seed_full_.resize(kinematics_.full_joint_names().size());
  velocity_.resize(names.size());
  if(has_base())
  {
    frames_.resize(kinematics_.tool_frames().size());
  }
  for(auto& frame : frames_)
  {
    frame.jacobian.resize(6, names.size());
  }
}

void MobileManipulatorWbcModel::configure_centroidal_dynamics(const std::string& urdf_xml,
                                                              const CentroidalConfig& config)
{
  evaluated_ = false;
  centroidal_ =
      config.enabled ? std::make_unique<CentroidalDynamics>(kinematics_, urdf_xml, base_indices(), config) : nullptr;
}

std::span<const robot_kinematics_interface::FrameKinematics>
MobileManipulatorWbcModel::evaluate(const MobileManipulatorWbcState& state, std::span<const double> reference)
{
  evaluated_ = false;
  if(state.dq_full.size() != state.q_full.size() || !state.dq_full.allFinite())
  {
    throw std::invalid_argument("Expected a finite velocity for every WBC model joint");
  }
  const auto& indices = kinematics_.active_indices();
  if(state.q_full.size() != seed_full_.size() || !state.q_full.allFinite() ||
     (!reference.empty() && reference.size() != indices.size()))
  {
    throw std::invalid_argument("Invalid WBC measured state or command reference");
  }
  q_measured_ = state.q_full(indices);
  if(!reference.empty())
  {
    seed_full_ = state.q_full;
    for(Eigen::Index i = 0; i < q_measured_.size(); ++i)
    {
      if(i != xy_[0] && i != xy_[1] && i != yaw_)
      {
        seed_full_[indices[i]] = reference[i];
      }
    }
  }
  const auto& seed = reference.empty() ? state.q_full : seed_full_;
  const auto frames = kinematics_.evaluate(seed);
  joint_frames_ = frames;
  q_active_ = seed(indices);
  velocity_ = state.dq_full(indices);
  if(centroidal_)
  {
    // The accepted position reference can lead the robot. Balance uses the measured pose and twist.
    centroidal_->evaluate(state.q_full, state.dq_full);
  }
  if(!has_base())
  {
    evaluated_ = true;
    return frames;
  }
  root_R_base_ = Eigen::Rotation2Dd(q_active_[yaw_]).toRotationMatrix();
  velocity_(xy_) = (root_R_base_.transpose() * velocity_(xy_)).eval();
  for(size_t i = 0; i < frames.size(); ++i)
  {
    frames_[i] = frames[i];
    // Only the translational base columns change, regardless of their order.
    frames_[i].jacobian(Eigen::all, xy_) = frames[i].jacobian(Eigen::all, xy_) * root_R_base_;
  }
  evaluated_ = true;
  return frames_;
}

ArmManipulability MobileManipulatorWbcModel::manipulability(std::size_t frame_index,
                                                            std::span<const Eigen::Index> joint_indices) const
{
  require_state();
  const auto count = static_cast<Eigen::Index>(joint_indices.size());
  if(frame_index >= joint_frames_.size() || count < 6 || count > q_active_.size())
  {
    throw std::invalid_argument("Expected a valid TCP and at least six arm joints for spatial manipulability");
  }
  const auto& full = joint_frames_[frame_index].jacobian;
  Eigen::MatrixXd J(6, count);
  for(Eigen::Index i = 0; i < count; ++i)
  {
    const auto col = joint_indices[i];
    if(col < 0 || col >= full.cols() || col == xy_[0] || col == xy_[1] || col == yaw_ ||
       std::find(joint_indices.begin(), joint_indices.begin() + i, col) != joint_indices.begin() + i)
    {
      throw std::invalid_argument("Invalid or duplicate arm manipulability column");
    }
    J.col(i) = full.col(col);
    if(!J.col(i).allFinite() || J.col(i).isZero())
    {
      throw std::invalid_argument("Invalid Jacobian or arm joint outside the selected TCP chain");
    }
  }

  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
  if(svd.info() != Eigen::Success || !svd.singularValues().allFinite())
  {
    throw std::runtime_error("Arm Jacobian SVD failed");
  }
  const auto& sigma = svd.singularValues();
  ArmManipulability result{ sigma.prod(), sigma.minCoeff(), Eigen::VectorXd::Zero(count) };
  if(svd.rank() < 6)
  {
    // The unsigned volume need not be differentiable at a singularity.
    result.value = 0.;
    return result;
  }

  // dm/dJ = U diag(product of all other singular values) V^T. Avoid dividing by sigma_min.
  Eigen::Matrix<double, 6, 1> partial;
  for(Eigen::Index i = 0; i < 6; ++i)
  {
    partial[i] = sigma.head(i).prod() * sigma.tail(5 - i).prod();
  }
  const Eigen::MatrixXd dmdJ = svd.matrixU() * partial.asDiagonal() * svd.matrixV().transpose();
  // Contract with the serial-chain Hessian directly. The linear block is symmetric in i,j.
  for(Eigen::Index i = 0; i < count; ++i)
  {
    const auto axis = J.col(i).tail<3>();
    for(Eigen::Index j = i; j < count; ++j)
    {
      const auto linear = axis.cross(J.col(j).head<3>());
      result.gradient[i] += dmdJ.col(j).head<3>().dot(linear);
      if(i != j)
      {
        result.gradient[j] += dmdJ.col(i).head<3>().dot(linear);
        result.gradient[i] += dmdJ.col(j).tail<3>().dot(axis.cross(J.col(j).tail<3>()));
      }
    }
  }
  if(!std::isfinite(result.value) || !result.gradient.allFinite())
  {
    throw std::runtime_error("Non-finite arm manipulability");
  }
  return result;
}

void MobileManipulatorWbcModel::to_joint_rates(Eigen::Ref<Eigen::VectorXd> velocity) const
{
  require_state();
  if(velocity.size() != velocity_.size() || !velocity.allFinite())
  {
    throw std::invalid_argument("Expected one finite velocity per WBC variable");
  }
  if(has_base())
  {
    velocity(xy_) = (root_R_base_ * velocity(xy_)).eval();
  }
}

void MobileManipulatorWbcModel::require_state() const
{
  if(!evaluated_)
  {
    throw std::logic_error("Evaluate the WBC model before reading its state");
  }
}
}  // namespace robot_solver_interface
