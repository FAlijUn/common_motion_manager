#pragma once

#include <robot_common/triple_buffer.hpp>
#include <robot_motion_hardware/hardware_command.hpp>
#include <robot_motion_hardware/hardware_state.hpp>
#include <robot_mujoco_interfaces/msg/mujoco_state.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp/logger.hpp>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace robot_mujoco_model
{
class MujocoModel;
}

namespace urdf
{
class Model;
}

namespace robot_motion_hardware
{
class MujocoSimulationInterface;
class MujocoStatePublisher;
class VirtualSupport;

class MujocoHardware final : public hardware_interface::SystemInterface
{
public:
  MujocoHardware();
  ~MujocoHardware() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // Host thread only. The next read or lifecycle transition may update this snapshot.
  const HardwareState& hardware_state() const noexcept { return state_; }

  // The publisher owns the read slot whenever the simulation thread is running.
  // Consume the frame before the next acquisition or activation.
  const robot_mujoco_interfaces::msg::MujocoState* try_acquire_mujoco_state() noexcept;

private:
  enum class HardwareMode
  {
    kPassive,
    kHold,
    kControl
  };

  struct Joint
  {
    std::string name;
    int qpos;
    int dof;
    double lower;
    double upper;

    // Owned by the simulation thread while active.
    HardwareMode mode{HardwareMode::kPassive};
    double hold_position{};
    bool impedance_control{};
  };

  struct ImuOffsets
  {
    int orientation;
    int angular_velocity;
    int linear_acceleration;
  };

  ImuOffsets map_imu(const std::string& frame) const;
  Joint map_joint(const hardware_interface::ComponentInfo& joint, const urdf::Model& urdf) const;
  void initialize_virtual_support(const hardware_interface::HardwareInfo& info);
  hardware_interface::CallbackReturn start_simulation();
  void enter_hold();
  void run(std::stop_token stop_token);
  bool step();
  bool physics_step(const HardwareCommand& frame);
  void update_hold(const HardwareCommand& frame);
  bool publish_state();
  void publish_mujoco_state();
  bool receive_state();
  void publish_command();
  void clear_commands();
  hardware_interface::CallbackReturn stop(bool release_support = true);

  const rclcpp::Logger logger_;
  std::unique_ptr<robot_mujoco_model::MujocoModel> scene_;
  // The support borrows the scene and must be destroyed first.
  std::unique_ptr<VirtualSupport> virtual_support_;
  std::unique_ptr<MujocoSimulationInterface> simulation_interface_;
  double initial_lift_height_{};
  int physics_substeps_{ 1 };
  std::vector<Joint> joints_;
  std::vector<ImuOffsets> imu_offsets_;
  std::vector<double> hold_acceleration_;
  std::vector<double> hold_torque_;

  // Stable storage for the exported ros2_control handles. Only the host accesses it.
  HardwareState state_;
  HardwareCommand command_;
  HardwareCommand submitted_;

  std::optional<robot_common::TripleBuffer<HardwareState>> state_buffer_;
  std::optional<robot_common::TripleBuffer<HardwareCommand>> command_buffer_;
  std::optional<robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState>> mujoco_state_buffer_;
  std::unique_ptr<MujocoStatePublisher> state_publisher_;
  std::uint64_t state_sequence_{};
  double power_on_delay_{};
  std::atomic<bool> activation_pending_{ false };
  std::atomic<bool> failed_{ false };
  std::jthread simulation_thread_;
};
}  // namespace robot_motion_hardware
