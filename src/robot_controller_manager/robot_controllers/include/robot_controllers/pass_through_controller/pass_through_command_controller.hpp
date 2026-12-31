#pragma once

#include <controller_interface/controller_interface.hpp>
#include <robot_common/motion_target_reader.hpp>

namespace robot_controllers
{
class PassThroughCommandController final : public controller_interface::ControllerInterface,
                                           public robot_common::MotionTargetConsumer
{
public:
  controller_interface::CallbackReturn on_init() override;
  void connect_motion_targets(std::shared_ptr<const robot_common::MotionTargetReader> reader,
                              const std::vector<std::string>& controllers) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  struct Route
  {
    std::size_t group_index;
    std::size_t command_offset;
    std::size_t joint_count;
  };

  std::shared_ptr<const robot_common::MotionTargetReader> reader_;
  std::vector<Route> routes_;
  std::vector<std::string> command_names_;
};
}  // namespace robot_controllers
