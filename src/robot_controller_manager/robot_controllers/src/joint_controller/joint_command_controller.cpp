#include <robot_controllers/joint_controller/joint_command_controller.hpp>

#include <pluginlib/class_list_macros.hpp>
#include <robot_config/config_load.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <exception>
#include <string>

namespace robot_controllers
{
namespace
{
// A private quiet-NaN payload distinguishes an unwritten interface from an incoming NaN.
constexpr std::uint64_t kUnsetBits = 0x7ff8000000004a43ULL;
constexpr double kUnset = std::bit_cast<double>(kUnsetBits);
}  // namespace

controller_interface::CallbackReturn JointCommandController::on_init()
{
  try
  {
    config_ = robot_config::ConfigLoad::load_controller_config(get_node()->get_name());
    if(config_.trajectory.has_ruckig_limits())
    {
      ruckig_ = TrajectoryGenerator::create(config_, robot_common::ControlMode::kRuckig);
    }
    jtc_ = TrajectoryGenerator::create(config_, robot_common::ControlMode::kJtc);
    limits_ = { config_.max_position, config_.max_velocity, config_.max_effort, config_.max_kp, config_.max_kd };
    return controller_interface::CallbackReturn::SUCCESS;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}

controller_interface::CallbackReturn JointCommandController::on_configure(const rclcpp_lifecycle::State&)
{
  targets_.resize(config_.joints.size());
  motion_.resize(config_.joints.size());
  reference_interfaces_.assign(config_.joints.size() * robot_motion_hardware::kCommandFields.size() + 2, kUnset);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration JointCommandController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration result{ controller_interface::interface_configuration_type::INDIVIDUAL };
  for(const auto& joint : config_.joints)
  {
    for(const auto& field : robot_motion_hardware::kCommandFields)
    {
      result.names.push_back(joint + "/" + field.name);
    }
  }
  return result;
}

controller_interface::InterfaceConfiguration JointCommandController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration result{ controller_interface::interface_configuration_type::INDIVIDUAL };
  for(const auto& joint : config_.joints)
  {
    result.names.push_back(joint + "/position");
    result.names.push_back(joint + "/velocity");
  }
  return result;
}

std::vector<hardware_interface::CommandInterface> JointCommandController::on_export_reference_interfaces()
{
  std::vector<hardware_interface::CommandInterface> refs;
  const auto config = command_interface_configuration();
  for(std::size_t i = 0; i < config.names.size(); ++i)
  {
    refs.emplace_back(get_node()->get_name(), config.names[i], &reference_interfaces_[i]);
  }
  refs.emplace_back(get_node()->get_name(), "control_mode", &reference_interfaces_[config.names.size()]);
  refs.emplace_back(get_node()->get_name(), "minimum_duration", &reference_interfaces_[config.names.size() + 1]);
  return refs;
}

controller_interface::CallbackReturn JointCommandController::on_activate(const rclcpp_lifecycle::State&)
{
  const auto matches = [](const auto& config, const auto& handles) {
    return config.names.size() == handles.size() &&
           std::equal(config.names.begin(), config.names.end(), handles.begin(),
                      [](const auto& name, const auto& handle) { return name == handle.get_name(); });
  };
  if(!matches(command_interface_configuration(), command_interfaces_) ||
     !matches(state_interface_configuration(), state_interfaces_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Missing or misordered joint command or state interfaces");
    return controller_interface::CallbackReturn::FAILURE;
  }
  clear_commands();
  if(!is_in_chained_mode())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "JointCommandController requires set_chained_mode(true) before activation");
    return controller_interface::CallbackReturn::FAILURE;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type JointCommandController::update_reference_from_subscribers()
{
  // Required by ChainableControllerInterface and only called outside chained mode.
  return controller_interface::return_type::ERROR;
}

bool JointCommandController::read_trajectory_options()
{
  // Unwritten group fields inherit the YAML default on each new joint frame.
  const auto offset = command_interfaces_.size();
  const double mode = reference_interfaces_[offset];
  const double duration = reference_interfaces_[offset + 1];
  const double requested = std::bit_cast<std::uint64_t>(mode) == kUnsetBits ?
                               static_cast<double>(config_.control_mode) : mode;
  minimum_duration_ = std::bit_cast<std::uint64_t>(duration) == kUnsetBits ? 0.0 : duration;
  if(!std::isfinite(minimum_duration_) || minimum_duration_ < 0)
  {
    return false;
  }

  TrajectoryGenerator* next = nullptr;
  if(requested == static_cast<double>(robot_common::ControlMode::kRuckig))
  {
    if(!ruckig_) return false;
    next = ruckig_.get();
  }
  else if(requested == static_cast<double>(robot_common::ControlMode::kJtc))
  {
    if(minimum_duration_ == 0.0) minimum_duration_ = config_.trajectory.duration;
    if(minimum_duration_ <= 0.0) return false;
    next = jtc_.get();
  }
  else if(requested != static_cast<double>(robot_common::ControlMode::kDirect))
  {
    return false;
  }
  if(next != generator_)
  {
    if(generator_) generator_->reset();
    generator_ = next;
  }
  return true;
}

controller_interface::return_type JointCommandController::update_and_write_commands(const rclcpp::Time&,
                                                                                    const rclcpp::Duration& period)
{
  const double dt = period.seconds();
  if(dt < 0 || command_interfaces_.size() + 2 != reference_interfaces_.size())
  {
    clear_commands();
    return controller_interface::return_type::ERROR;
  }
  // Consume a full frame once. Repeated identical frames refresh the watchdog, stale references do not.
  const bool fresh = std::any_of(reference_interfaces_.begin(), reference_interfaces_.end(),
                                 [](double value) { return std::bit_cast<std::uint64_t>(value) != kUnsetBits; });
  const bool seed_motion = !tracking_ || !generator_;
  if(fresh)
  {
    if(!read_trajectory_options())
    {
      clear_commands();
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid group mode, duration or missing trajectory limits");
      return controller_interface::return_type::ERROR;
    }
    std::size_t i = 0;
    for(auto& target : targets_)
    {
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        target.*field.value = reference_interfaces_[i++];
      }
      if(!target.valid())
      {
        clear_commands();
        RCLCPP_ERROR(get_node()->get_logger(), "Incomplete or invalid joint command frame");
        return controller_interface::return_type::ERROR;
      }
      for(const auto& field : robot_motion_hardware::kCommandFields)
      {
        const double limit = limits_.*field.value;
        target.*field.value = std::clamp(target.*field.value, -limit, limit);
      }
    }
    std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), kUnset);
    tracking_ = true;
    age_ = 0;
  }
  if(!tracking_)
  {
    return controller_interface::return_type::OK;
  }
  if(!fresh)
  {
    age_ += dt;
  }
  if(age_ >= config_.command_timeout)
  {
    clear_commands();
    RCLCPP_WARN(get_node()->get_logger(), "Command timeout, cleared joint group");
    return controller_interface::return_type::OK;
  }
  if(generator_ && !advance_trajectory(dt, seed_motion))
  {
    clear_commands();
    RCLCPP_ERROR(get_node()->get_logger(), "Invalid state, infeasible trajectory or joint command limit exceeded");
    return controller_interface::return_type::ERROR;
  }
  // Scaling both gains and feedforward scales the resulting torque only once.
  ramp_time_ = std::min(config_.ramp_duration, ramp_time_ + dt);
  const double scale = config_.ramp_duration > 0 ? ramp_time_ / config_.ramp_duration : 1.0;
  std::size_t i = 0;
  for(std::size_t joint = 0; joint < targets_.size(); ++joint)
  {
    auto target = targets_[joint];
    if(generator_)
    {
      target.position = motion_[joint].position;
      target.velocity = motion_[joint].velocity;
    }
    target.effort *= scale;
    target.kp *= scale;
    target.kd *= scale;
    for(const auto& field : robot_motion_hardware::kCommandFields)
    {
      command_interfaces_[i++].set_value(target.*field.value);
    }
  }
  return controller_interface::return_type::OK;
}

bool JointCommandController::advance_trajectory(double dt, bool first_frame)
{
  if(state_interfaces_.size() != 2 * motion_.size())
  {
    return false;
  }
  if(first_frame)
  {
    for(std::size_t i = 0; i < motion_.size(); ++i)
    {
      motion_[i] = { state_interfaces_[2 * i].get_value(), state_interfaces_[2 * i + 1].get_value(), 0.0 };
    }
  }
  if(!generator_->update(dt, targets_, motion_, minimum_duration_))
  {
    return false;
  }
  // A spline may overshoot even when both endpoints are legal. Reject the whole frame before writing.
  return std::all_of(motion_.begin(), motion_.end(), [this](const auto& state) {
    return std::abs(state.position) <= limits_.position && std::abs(state.velocity) <= limits_.velocity;
  });
}

void JointCommandController::clear_commands()
{
  if(generator_)
  {
    generator_->reset();
    generator_ = nullptr;
  }
  tracking_ = false;
  ramp_time_ = 0;
  age_ = 0;
  std::fill(reference_interfaces_.begin(), reference_interfaces_.end(), kUnset);
  for(auto& command : command_interfaces_)
  {
    command.set_value(0.0);
  }
}

controller_interface::CallbackReturn JointCommandController::stop()
{
  clear_commands();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointCommandController::on_deactivate(const rclcpp_lifecycle::State&)
{
  return stop();
}
controller_interface::CallbackReturn JointCommandController::on_shutdown(const rclcpp_lifecycle::State&)
{
  return stop();
}
controller_interface::CallbackReturn JointCommandController::on_error(const rclcpp_lifecycle::State&)
{
  return stop();
}
}  // namespace robot_controllers

PLUGINLIB_EXPORT_CLASS(robot_controllers::JointCommandController, controller_interface::ChainableControllerInterface)
