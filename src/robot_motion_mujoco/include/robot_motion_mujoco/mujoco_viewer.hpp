#pragma once

#include <robot_common/triple_buffer.hpp>
#include <robot_mujoco_interfaces/msg/mujoco_state.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <chrono>
#include <cstddef>
#include <vector>

namespace robot_motion_mujoco
{
class MujocoViewer
{
public:
  explicit MujocoViewer(const robot_model_interface::RobotDescription& description);
  void run();

private:
  void update(const mjModel& model, mjData& data);
  void draw_status() const;

  std::vector<std::byte> model_bytes_;
  robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState::ConstSharedPtr> frames_;

  // Studio serializes the model and GUI callbacks with its physics mutex.
  std::chrono::steady_clock::time_point last_frame_{};
  double time_{};
  bool invalid_frame_{};
  bool attached_{};
};
}  // namespace robot_motion_mujoco
