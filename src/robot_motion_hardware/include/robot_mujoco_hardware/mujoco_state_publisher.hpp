#pragma once

#include <robot_common/triple_buffer.hpp>
#include <robot_mujoco_interfaces/msg/mujoco_state.hpp>

#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>

#include <thread>

namespace robot_motion_hardware
{
class MujocoStatePublisher
{
public:
  explicit MujocoStatePublisher(robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState>& frames);
  void start();
  void stop();

private:
  void run(std::stop_token token);

  robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState>& frames_;
  rclcpp::Node node_;
  rclcpp::Publisher<robot_mujoco_interfaces::msg::MujocoState>::SharedPtr publisher_;
  std::jthread thread_;
};
}  // namespace robot_motion_hardware
