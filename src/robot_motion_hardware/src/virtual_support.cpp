#include <robot_mujoco_hardware/virtual_support.hpp>
#include <robot_motion_hardware/hardware_error.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <algorithm>
#include <cmath>

namespace robot_motion_hardware
{
namespace
{
bool valid_pose(const double* q)
{
  return std::all_of(q, q + 7, [](double value) { return std::isfinite(value); }) &&
         std::abs(mju_norm(q + 3, 4) - 1.0) < 1e-4;
}

bool limit_norm(double* vector, double limit)
{
  const double norm = mju_norm3(vector);
  if(!std::isfinite(norm))
  {
    return false;
  }
  if(norm > limit)
  {
    mju_scl3(vector, vector, limit / norm);
  }
  return true;
}
}  // namespace

VirtualSupport::VirtualSupport(robot_mujoco_model::MujocoModel& scene, const VirtualSupportConfig& config)
  : scene_(scene), config_(config)
{
  const auto& model = scene_.model();
  const int body = mj_name2id(&model, mjOBJ_BODY, config.body.c_str());
  if(body <= 0)
  {
    throw_config_error("Unknown virtual support body: " + config.body);
  }
  // G1's pelvis is welded to base_link. A limb or a fixed base cannot carry this support.
  root_ = model.body_weldid[body];
  if(root_ <= 0 || model.body_jntnum[root_] != 1 || model.jnt_type[model.body_jntadr[root_]] != mjJNT_FREE)
  {
    throw_config_error("Virtual support requires a body rigidly attached to a floating base: " + config.body);
  }
  const int joint = model.body_jntadr[root_];
  qpos_ = model.jnt_qposadr[joint];
  dof_ = model.jnt_dofadr[joint];
  for(const double value : { config.position_kp, config.position_kd, config.orientation_kp, config.orientation_kd,
                             config.max_force, config.max_torque, config.max_lift_speed })
  {
    if(!std::isfinite(value) || value <= 0.0)
    {
      throw_config_error("Virtual support gains and limits must be finite and positive");
    }
  }
}

VirtualSupport::~VirtualSupport()
{
  release();
}

bool VirtualSupport::enable() noexcept
{
  if(enabled_)
  {
    return true;
  }
  const auto* q = scene_.data().qpos + qpos_;
  if(!valid_pose(q))
  {
    return false;
  }
  mju_copy3(anchor_.data(), q);
  mju_copy4(orientation_.data(), q + 3);
  target_height_ = anchor_[2];
  enabled_ = true;
  return true;
}

bool VirtualSupport::set_target_height(double height) noexcept
{
  if(!enabled_ || !std::isfinite(height))
  {
    return false;
  }
  target_height_ = height;
  return true;
}

double VirtualSupport::height() const noexcept
{
  return scene_.data().qpos[qpos_ + 2];
}

void VirtualSupport::release() noexcept
{
  if(enabled_)
  {
    mju_zero(scene_.data().qfrc_applied + dof_, 6);
    enabled_ = false;
  }
}

bool VirtualSupport::update() noexcept
{
  if(!enabled_)
  {
    return true;
  }
  const auto& model = scene_.model();
  auto& data = scene_.data();
  const auto* q = data.qpos + qpos_;
  const auto* v = data.qvel + dof_;
  if(!valid_pose(q) || !std::all_of(v, v + 6, [](double value) { return std::isfinite(value); }))
  {
    release();
    return false;
  }

  const double step = config_.max_lift_speed * model.opt.timestep;
  anchor_[2] += std::clamp(target_height_ - anchor_[2], -step, step);

  // Free-joint translation is expressed in world axes. The hoist can pull up, never push down.
  double force[3];
  for(int i = 0; i < 3; ++i)
  {
    force[i] = config_.position_kp * (anchor_[i] - q[i]) - config_.position_kd * v[i];
  }
  if(!(model.opt.disableflags & mjDSBL_GRAVITY))
  {
    force[2] -= model.body_subtreemass[root_] * model.opt.gravity[2];
  }
  force[2] = std::max(force[2], 0.0);

  // mju_subQuat returns the shortest rotation in the current local frame, like free-joint angular velocity.
  double torque[3];
  mju_subQuat(torque, orientation_.data(), q + 3);
  for(int i = 0; i < 3; ++i)
  {
    torque[i] = config_.orientation_kp * torque[i] - config_.orientation_kd * v[3 + i];
  }
  if(!limit_norm(force, config_.max_force) || !limit_norm(torque, config_.max_torque))
  {
    release();
    return false;
  }
  mju_copy3(data.qfrc_applied + dof_, force);
  mju_copy3(data.qfrc_applied + dof_ + 3, torque);
  return true;
}
}  // namespace robot_motion_hardware
