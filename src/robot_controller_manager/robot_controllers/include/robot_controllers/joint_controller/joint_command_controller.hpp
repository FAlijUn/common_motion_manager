#pragma once

#include <controller_interface/chainable_controller_interface.hpp>
#include <robot_config/controller_config.hpp>
#include <robot_controllers/joint_controller/trajectory/trajectory_generator.hpp>
#include <robot_motion_hardware/joint_command.hpp>

#include <memory>
#include <vector>

namespace robot_controllers
{
class JointCommandController final : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State&) override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;
  controller_interface::return_type update_reference_from_subscribers() override;
  controller_interface::return_type update_and_write_commands(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
  bool read_trajectory_options();
  bool advance_trajectory(double dt, bool first_frame);
  void clear_commands();
  controller_interface::CallbackReturn stop();

  robot_config::ControllerConfig config_;
  std::unique_ptr<TrajectoryGenerator> ruckig_;
  std::unique_ptr<TrajectoryGenerator> jtc_;
  TrajectoryGenerator* generator_{};  // Non-owning, null in direct mode.
  std::vector<JointMotionState> motion_;
  std::vector<robot_motion_hardware::JointCommand> targets_;
  robot_motion_hardware::JointCommand limits_;
  double minimum_duration_{};
  double age_{};
  double ramp_time_{};
  bool tracking_{ false };
};
}  // namespace robot_controllers
