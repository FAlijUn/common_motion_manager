#pragma once

#include <robot_motion_hardware/joint_command.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp/logger.hpp>

#include <memory>
#include <string>
#include <vector>

namespace robot_motion_mujoco
{
class MujocoModel;
}

namespace urdf
{
class Model;
}

namespace robot_motion_hardware
{
class MujocoHardware final : public hardware_interface::SystemInterface
{
public:
  MujocoHardware();
  ~MujocoHardware() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start_interfaces, const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  struct Joint
  {
    std::string name;
    int qpos;
    int dof;
    double lower;
    double upper;
    double position{};
    double velocity{};
    double effort{};
    JointCommand command{};
  };

  Joint map_joint(const hardware_interface::ComponentInfo& joint, const urdf::Model& urdf) const;
  hardware_interface::return_type sample();
  void clear(Joint& joint);
  hardware_interface::CallbackReturn stop();

  const rclcpp::Logger logger_;
  std::unique_ptr<robot_motion_mujoco::MujocoModel> scene_;
  std::vector<Joint> joints_;
  bool active_{false};
};
}  // namespace robot_motion_hardware
