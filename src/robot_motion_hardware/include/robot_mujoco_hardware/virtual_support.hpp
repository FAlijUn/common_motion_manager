#pragma once

#include <array>
#include <string>

namespace robot_mujoco_model
{
class MujocoModel;
}

namespace robot_motion_hardware
{
struct VirtualSupportConfig
{
  std::string body{ "pelvis" };
  double position_kp{ 12000.0 };   // N/m
  double position_kd{ 700.0 };     // N s/m
  double orientation_kp{ 450.0 };  // N m/rad
  double orientation_kd{ 10.0 };   // N m s/rad
  double max_force{ 900.0 };       // N
  double max_torque{ 150.0 };      // N m
  double max_lift_speed{ 0.1 };    // m/s
};

// Simulation thread only. The scene must outlive the support. While enabled, the
// support owns the free joint's six qfrc_applied entries, including on release.
class VirtualSupport
{
public:
  explicit VirtualSupport(robot_mujoco_model::MujocoModel& scene, const VirtualSupportConfig& config = {});
  ~VirtualSupport();
  VirtualSupport(const VirtualSupport&) = delete;
  VirtualSupport& operator=(const VirtualSupport&) = delete;

  // Capture the current floating-base pose once. Heights are world Z in metres.
  bool enable() noexcept;
  bool set_target_height(double height) noexcept;
  void release() noexcept;
  // Call once before each mj_step. A false result clears the support and signals invalid physics data.
  bool update() noexcept;

  bool enabled() const noexcept
  {
    return enabled_;
  }
  double height() const noexcept;
  double target_height() const noexcept
  {
    return target_height_;
  }
  double reference_height() const noexcept
  {
    return anchor_[2];
  }

private:
  robot_mujoco_model::MujocoModel& scene_;
  VirtualSupportConfig config_;
  int root_{};
  int qpos_{};
  int dof_{};
  bool enabled_{};
  std::array<double, 3> anchor_{};
  std::array<double, 4> orientation_{};
  double target_height_{};
};
}  // namespace robot_motion_hardware
