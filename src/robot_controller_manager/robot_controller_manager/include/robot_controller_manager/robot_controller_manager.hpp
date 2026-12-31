#pragma once

#include <robot_controller_manager/controller_info.hpp>
#include <robot_controller_manager/controller_switch.hpp>

#include <controller_interface/chainable_controller_interface.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/context.hpp>
#include <rclcpp/logger.hpp>
#include <robot_common/motion_target.hpp>
#include <robot_common/robot_state_reader.hpp>
#include <robot_config/robot_config.hpp>
#include <robot_model_interface/robot_model.hpp>

#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace robot_controller_manager
{
class MotionTargetBuffer;
class RobotStateBuffer;

class RobotControllerManager : public robot_common::ControllerSwitcher
{
public:
  RobotControllerManager();
  ~RobotControllerManager() override;

  RobotControllerManager(const RobotControllerManager&) = delete;
  RobotControllerManager& operator=(const RobotControllerManager&) = delete;

  // The host serializes lifecycle calls. Switch requests may come from the task thread.
  bool initialize(const robot_config::RobotConfig& config, const robot_model_interface::RobotModelInterface& model);

  // Configure all assembled controllers and activate only the startup selection.
  bool start();
  void stop();

  // Task thread only. Submission never waits for a control cycle. Rejection returns ID zero.
  [[nodiscard]] ControllerSwitchResult switch_controllers(const ControllerSwitchRequest& request) override;
  // The latest accepted ID stays queryable until the next successful submission.
  [[nodiscard]] std::optional<ControllerSwitchResult> switch_result(std::uint64_t request_id) const override;

  // Obtain on the host thread after start(). Each restart creates fresh channels for one task thread.
  std::shared_ptr<robot_common::MotionTargetPublisher> motion_targets() const;
  std::shared_ptr<robot_common::RobotStateReader> robot_state() const;
  bool running() const noexcept
  {
    return loop_->phase.load() == LoopPhase::kRunning;
  }

private:
  friend class ControlLoopTest;

  enum class LoopPhase
  {
    kStopped,
    kStarting,
    kRunning
  };

  struct LoopState
  {
    std::atomic<LoopPhase> phase{ LoopPhase::kStopped };
    std::atomic<bool> stop_requested{ false };
    // Startup belongs to the host until it hands cleanup over to the control thread.
    std::atomic<std::thread::id> owner{};
  };

  struct InterfaceNames
  {
    std::vector<std::string> commands;
    std::vector<std::string> states;
  };

  struct SwitchStep
  {
    ControllerInfo* info;
    bool activate;
    InterfaceNames original;
    // Runtime requests freeze the validated selection, including an empty ALL expansion.
    std::optional<InterfaceNames> requested;
  };

  // Non-owning pointers into controllers_. A plan is valid only for the current startup.
  struct ControllerSwitchPlan
  {
    std::vector<ControllerInfo*> activate;
    std::vector<ControllerInfo*> deactivate;
    std::vector<ControllerInfo*> next_active_controllers;
    std::vector<ControllerInfo*> previous_active_controllers;
    std::vector<SwitchStep> steps;
    // Read once for both dependency ordering and the resource conflict check.
    std::map<const ControllerInfo*, controller_interface::InterfaceConfiguration> command_configs;
  };

  enum class SwitchState
  {
    kIdle,
    kPreparing,
    kPending,
    kExecuting,
    kSucceeded,
    kActivationFailed,
    kDeactivationFailed,
    kRollbackFailed,
    kStopped
  };
  static_assert(std::atomic<SwitchState>::is_always_lock_free);

  struct SwitchSlot
  {
    // The task side owns the plan except between publishing kPending and receiving a terminal state.
    std::atomic<SwitchState> state{ SwitchState::kIdle };
    std::atomic<std::uint64_t> request_id{};
    ControllerSwitchPlan plan;
  };

  enum class HardwareOperation
  {
    kRead,
    kWrite
  };

  enum class HardwareErrorAction
  {
    kStop
  };

  bool initialize_hardware(const robot_config::HardwareConfig& config,
                           const robot_model_interface::RobotModelInterface& model);
  bool initialize_controllers(const robot_config::RobotConfig& config,
                              const robot_model_interface::RobotModelInterface& model);
  bool activate_hardware();
  bool configure_controllers();
  void connect_motion_targets();
  bool activate_controller(ControllerInfo& info, InterfaceNames* requested = nullptr);
  bool activate_assigned_controller(ControllerInfo& info, bool keep_loans_on_failure);
  bool deactivate_controller(ControllerInfo& info);
  // Resolve provider/consumer order before running any lifecycle callbacks.
  bool activate_controllers(const std::vector<std::string>& names);
  bool deactivate_controllers(const std::vector<std::string>& names);
  bool validate_switch_request(const ControllerSwitchRequest& request, std::string& error) const;
  bool build_switch_order(const ControllerSwitchRequest& request, ControllerSwitchPlan& plan, std::string& error);
  bool prepare_switch_plan(const ControllerSwitchRequest& request, ControllerSwitchPlan& plan, std::string& error);
  bool validate_switch_interfaces(ControllerSwitchPlan& plan, std::string& error) const;
  SwitchState execute_switch_plan(ControllerSwitchPlan& plan);
  void process_switch_request() noexcept;
  bool set_controllers_active(const std::vector<std::string>& names, bool active);
  bool register_reference_interfaces(ControllerInfo& info);
  bool unregister_reference_interfaces(ControllerInfo& info) noexcept;
  bool assign_interfaces(ControllerInfo& info);
  bool assign_interfaces(ControllerInfo& info, std::vector<std::string> command_names,
                         std::vector<std::string> state_names);
  void release_interfaces(ControllerInfo& info) noexcept;

  bool register_reference_interfaces();
  bool unregister_reference_interfaces() noexcept;
  bool assign_interfaces();
  void stop_components() noexcept;
  void deactivate_hardware() noexcept;
  bool shutdown_resources() noexcept;
  void run();
  bool read(const rclcpp::Time& time, const rclcpp::Duration& period);
  bool update(const rclcpp::Time& time, const rclcpp::Duration& period);
  bool write(const rclcpp::Time& time, const rclcpp::Duration& period);
  HardwareErrorAction handle_hardware_error(HardwareOperation operation,
                                            const hardware_interface::HardwareReadWriteStatus& status) const;

  const rclcpp::Logger logger_{ rclcpp::get_logger("RobotControllerManager") };
  robot_config::ControllerManagerConfig config_;
  std::unique_ptr<hardware_interface::ResourceManager> resource_manager_;
  // Plugin instances must be destroyed before their loader.
  std::unique_ptr<pluginlib::ClassLoader<controller_interface::ControllerInterface>> controller_loader_;
  std::unique_ptr<pluginlib::ClassLoader<controller_interface::ChainableControllerInterface>>
      chainable_controller_loader_;
  std::map<std::string, ControllerInfo> controllers_;
  std::vector<std::string> initial_active_controllers_;
  // Non-owning pointers in activation order. controllers_ is cleared only after all are removed.
  std::vector<ControllerInfo*> active_controllers_;
  SwitchSlot switch_slot_;
  std::shared_ptr<MotionTargetBuffer> motion_targets_;
  std::vector<std::string> state_joint_names_;
  std::shared_ptr<RobotStateBuffer> robot_state_;
  std::thread control_thread_;
  const std::shared_ptr<LoopState> loop_{ std::make_shared<LoopState>() };
  rclcpp::PreShutdownCallbackHandle pre_shutdown_;
};
}  // namespace robot_controller_manager
