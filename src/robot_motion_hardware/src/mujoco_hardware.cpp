#include <robot_mujoco_hardware/mujoco_hardware.hpp>
#include <robot_mujoco_hardware/mujoco_state_publisher.hpp>
#include <robot_motion_hardware/hardware_error.hpp>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/utilities.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <exception>
#include <unordered_set>

namespace robot_motion_hardware
{
namespace
{
double parse_number(const std::string& text, double fallback)
{
  if(text.empty())
  {
    return fallback;
  }
  double value{};
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if(result.ec != std::errc{} || result.ptr != end || !std::isfinite(value))
  {
    throw_config_error("Invalid MuJoCo numeric parameter: " + text);
  }
  return value;
}
}  // namespace

MujocoHardware::MujocoHardware() : logger_(rclcpp::get_logger("MujocoHardware"))
{
}

MujocoHardware::~MujocoHardware()
{
  stop();
}

MujocoHardware::Joint MujocoHardware::map_joint(const hardware_interface::ComponentInfo& joint,
                                                const urdf::Model& urdf) const
{
  const auto& model = scene_->model();
  std::unordered_set<std::string> states;
  for(const auto& state : joint.state_interfaces)
  {
    states.insert(state.name);
  }
  std::unordered_set<std::string> commands;
  for(const auto& command : joint.command_interfaces)
  {
    commands.insert(command.name);
  }
  if(joint.command_interfaces.size() != kCommandFields.size() ||
     !std::all_of(kCommandFields.begin(), kCommandFields.end(),
                  [&](const auto& field) { return commands.contains(field.name); }) ||
     joint.state_interfaces.size() != states.size() || !states.contains(hardware_interface::HW_IF_POSITION) ||
     !states.contains(hardware_interface::HW_IF_VELOCITY) ||
     states.size() != (states.contains(hardware_interface::HW_IF_EFFORT) ? 3u : 2u))
  {
    throw_config_error(
        "Expected position/velocity/effort/kp/kd commands and position/velocity states with optional effort: " +
        joint.name);
  }

  const auto source = urdf.getJoint(joint.name);
  const int id = mj_name2id(&model, mjOBJ_JOINT, joint.name.c_str());
  if(!source || source->mimic || id < 0 || (model.jnt_type[id] != mjJNT_HINGE && model.jnt_type[id] != mjJNT_SLIDE))
  {
    throw_config_error("Expected an independent scalar MuJoCo joint: " + joint.name);
  }
  if(!source->limits || !std::isfinite(source->limits->effort) || source->limits->effort <= 0)
  {
    throw_config_error("Missing positive URDF effort limit: " + joint.name);
  }
  const double limit = source->limits->effort;
  const auto& command = *std::find_if(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                                      [](const auto& item) { return item.name == hardware_interface::HW_IF_EFFORT; });
  const double lower = std::max(-limit, parse_number(command.min, -limit));
  const double upper = std::min(limit, parse_number(command.max, limit));
  if(lower > 0 || upper < 0)
  {
    throw_config_error("Effort range must allow zero: " + joint.name);
  }
  // Free joints use seven position coordinates and six velocity coordinates.
  return { joint.name, model.jnt_qposadr[id], model.jnt_dofadr[id], lower, upper };
}

hardware_interface::CallbackReturn MujocoHardware::on_init(const hardware_interface::HardwareInfo& info)
{
  if(SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try
  {
    if(info.joints.empty() || !info.sensors.empty() || !info.gpios.empty())
    {
      throw_config_error("MujocoHardware expects a joint-only system");
    }
    urdf::Model urdf;
    if(!urdf.initString(info.original_xml))
    {
      throw_config_error("Invalid MuJoCo hardware URDF");
    }
    robot_model_interface::RobotDescription description{ {}, info.original_xml, urdf.getName() };
    if(const auto path = info.hardware_parameters.find("source_path"); path != info.hardware_parameters.end())
    {
      description.source_path = path->second;
    }
    if(const auto delay = info.hardware_parameters.find("power_on_delay"); delay != info.hardware_parameters.end())
    {
      power_on_delay_ = parse_number(delay->second, 0.0);
      if(power_on_delay_ < 0.0)
      {
        throw_config_error("MuJoCo power_on_delay must be nonnegative");
      }
    }
    scene_ = std::make_unique<robot_mujoco_model::MujocoModel>(description);
    joints_.reserve(info.joints.size());
    std::unordered_set<std::string> names;
    for(const auto& joint : info.joints)
    {
      if(!names.insert(joint.name).second)
      {
        throw_config_error("Duplicate hardware joint: " + joint.name);
      }
      joints_.push_back(map_joint(joint, urdf));
    }
    hold_acceleration_.resize(scene_->model().nv);
    hold_torque_.resize(scene_->model().nv);
    state_ = HardwareState(joints_.size());
    command_ = HardwareCommand(joints_.size());
    submitted_ = HardwareCommand(joints_.size());
    state_buffer_.emplace(state_);
    command_buffer_.emplace(command_);
    robot_mujoco_interfaces::msg::MujocoState mujoco_state;
    mujoco_state.qpos.resize(scene_->model().nq);
    mujoco_state.qvel.resize(scene_->model().nv);
    mujoco_state_buffer_.emplace(mujoco_state);
    state_publisher_ = std::make_unique<MujocoStatePublisher>(*mujoco_state_buffer_);
    RCLCPP_INFO(logger_, "Loaded %zu joints with five command interfaces each, timestep=%.6f s", joints_.size(),
                scene_->model().opt.timestep);
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  catch(const LoggedConfigError&)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "%s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

std::vector<hardware_interface::StateInterface> MujocoHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto& joint = state_.joints[i];
    for(const auto& state : info_.joints[i].state_interfaces)
    {
      double* value = &joint.effort;
      if(state.name == hardware_interface::HW_IF_POSITION)
      {
        value = &joint.position;
      }
      if(state.name == hardware_interface::HW_IF_VELOCITY)
      {
        value = &joint.velocity;
      }
      interfaces.emplace_back(joints_[i].name, state.name, value);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> MujocoHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(joints_.size() * kCommandFields.size());
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    for(const auto& field : kCommandFields)
    {
      interfaces.emplace_back(joints_[i].name, field.name, &(command_.joints[i].*field.value));
    }
  }
  return interfaces;
}

hardware_interface::CallbackReturn MujocoHardware::on_configure(const rclcpp_lifecycle::State&)
{
  stop();
  scene_->reset();
  failed_ = false;
  if(!publish_state())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  receive_state();
  if(power_on_delay_ > 0.0)
  {
    for(auto& joint : joints_)
    {
      joint.mode = HardwareMode::kPassive;
    }
    RCLCPP_INFO(logger_, "MuJoCo passive: zero drive torque for %.3f s before power-on", power_on_delay_);
    return start_simulation();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoHardware::on_cleanup(const rclcpp_lifecycle::State&)
{
  return stop();
}

hardware_interface::CallbackReturn MujocoHardware::on_activate(const rclcpp_lifecycle::State&)
{
  if(!state_publisher_ || failed_ || !rclcpp::ok())
  {
    RCLCPP_ERROR(logger_, "Activation requires a healthy MuJoCo simulation and an active ROS context");
    return hardware_interface::CallbackReturn::ERROR;
  }
  clear_commands();
  publish_command();
  if(simulation_thread_.joinable())
  {
    // Only the physics thread touches mjData. Wait on the lifecycle thread, before controllers start.
    activation_pending_ = true;
    while(activation_pending_ && !failed_ && rclcpp::ok())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if(failed_ || !rclcpp::ok())
    {
      RCLCPP_ERROR(logger_, "MuJoCo stopped before power-on");
      stop();
      return hardware_interface::CallbackReturn::ERROR;
    }
    receive_state();
  }
  else
  {
    // Zero delay or reactivation after a stop. No other thread owns the scene.
    enter_hold();
    if(start_simulation() != hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(logger_, "MuJoCo powered on: holding %zu joints until controller takeover", joints_.size());
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MujocoHardware::enter_hold()
{
  for(auto& joint : joints_)
  {
    joint.mode = HardwareMode::kHold;
    joint.hold_position = scene_->data().qpos[joint.qpos];
    joint.impedance_control = false;
  }
}

hardware_interface::CallbackReturn MujocoHardware::start_simulation()
{
  try
  {
    simulation_thread_ = std::jthread([this](std::stop_token token) { run(token); });
    state_publisher_->start();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to start MuJoCo threads: %s", error.what());
    stop();
    return hardware_interface::CallbackReturn::ERROR;
  }
}

hardware_interface::CallbackReturn MujocoHardware::on_deactivate(const rclcpp_lifecycle::State&)
{
  return stop();
}

hardware_interface::CallbackReturn MujocoHardware::on_shutdown(const rclcpp_lifecycle::State&)
{
  const auto result = stop();
  state_publisher_.reset();
  return result;
}

hardware_interface::CallbackReturn MujocoHardware::on_error(const rclcpp_lifecycle::State&)
{
  return stop();
}

hardware_interface::return_type
MujocoHardware::perform_command_mode_switch(const std::vector<std::string>&,
                                            const std::vector<std::string>& stop_interfaces)
{
  bool changed = false;
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& name = joints_[i].name;
    for(const auto& key : stop_interfaces)
    {
      const auto slash = key.rfind('/');
      if(slash == name.size() && key.compare(0, slash, name) == 0)
      {
        command_.joints[i] = {};
        submitted_.joints[i] = {};
        changed = true;
        break;
      }
    }
  }
  // Do not submit pending edits to other joints before the next write().
  if(changed && simulation_thread_.joinable())
  {
    publish_command();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoHardware::read(const rclcpp::Time&, const rclcpp::Duration&)
{
  if(failed_)
  {
    return hardware_interface::return_type::ERROR;
  }
  receive_state();
  return hardware_interface::return_type::OK;
}

void MujocoHardware::receive_state()
{
  if(!state_buffer_->try_acquire())
  {
    return;
  }
  const auto& frame = state_buffer_->read_buffer();
  std::copy(frame.joints.begin(), frame.joints.end(), state_.joints.begin());
  state_.sequence = frame.sequence;
  state_.stamp = frame.stamp;
}

hardware_interface::return_type MujocoHardware::write(const rclcpp::Time&, const rclcpp::Duration&)
{
  if(failed_)
  {
    return hardware_interface::return_type::ERROR;
  }
  if(!simulation_thread_.joinable())
  {
    return hardware_interface::return_type::OK;
  }
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    if(!command_.joints[i].valid())
    {
      RCLCPP_ERROR(logger_, "Invalid joint command for %s", joints_[i].name.c_str());
      stop();
      return hardware_interface::return_type::ERROR;
    }
  }
  std::copy(command_.joints.begin(), command_.joints.end(), submitted_.joints.begin());
  publish_command();
  return hardware_interface::return_type::OK;
}

void MujocoHardware::publish_command()
{
  auto& frame = command_buffer_->write_buffer();
  std::copy(submitted_.joints.begin(), submitted_.joints.end(), frame.joints.begin());
  frame.sequence = ++submitted_.sequence;
  frame.stamp = std::chrono::steady_clock::now();
  command_buffer_->publish();
}

void MujocoHardware::run(std::stop_token stop_token)
{
  try
  {
    rclcpp::WallRate rate(1.0 / scene_->model().opt.timestep);
    while(!stop_token.stop_requested())
    {
      const bool activating = activation_pending_ && scene_->data().time >= power_on_delay_;
      if(activating)
      {
        enter_hold();
      }
      if(!rclcpp::ok() || !step() || !publish_state())
      {
        failed_ = true;
        return;
      }
      if(activating)
      {
        activation_pending_ = false;
      }
      rate.sleep();
    }
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "MuJoCo simulation thread failed: %s", error.what());
    failed_ = true;
  }
}

void MujocoHardware::update_hold(const HardwareCommand& frame)
{
  const auto& model = scene_->model();
  auto& data = scene_->data();
  // Critically damped position error dynamics. Scale the gains by joint inertia below.
  constexpr double omega = 40.0;  // rad/s
  bool holding = false;
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto& joint = joints_[i];
    const auto& command = frame.joints[i];
    if(joint.mode == HardwareMode::kPassive)
    {
      continue;
    }
    const bool impedance = command.kp > 0.0 || command.kd > 0.0;
    if(impedance || command.effort != 0.0)
    {
      joint.mode = HardwareMode::kControl;
      joint.impedance_control = impedance;
    }
    else if(joint.mode == HardwareMode::kControl && joint.impedance_control)
    {
      // A cleared impedance command releases the joint. Zero in a torque stream is still a command.
      joint.mode = HardwareMode::kHold;
      joint.hold_position = data.qpos[joint.qpos];
      joint.impedance_control = false;
    }
    if(joint.mode == HardwareMode::kHold)
    {
      holding = true;
      hold_acceleration_[joint.dof] = omega * omega * (joint.hold_position - data.qpos[joint.qpos]) -
                                      2.0 * omega * data.qvel[joint.dof];
    }
    else
    {
      hold_acceleration_[joint.dof] = 0.0;
    }
  }
  if(holding)
  {
    // Unactuated coordinates (including the floating root) never receive a holding torque.
    mj_mulM(&model, &data, hold_torque_.data(), hold_acceleration_.data());
  }
}

bool MujocoHardware::step()
{
  // Hold the last target, but recompute impedance using the current physics state every step.
  command_buffer_->try_acquire();
  const auto& frame = command_buffer_->read_buffer();
  update_hold(frame);
  auto& data = scene_->data();
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    const auto& command = frame.joints[i];
    if(joint.mode == HardwareMode::kPassive)
    {
      data.qfrc_applied[joint.dof] = 0.0;
      continue;
    }
    const double torque = joint.mode == HardwareMode::kHold ?
                              hold_torque_[joint.dof] + data.qfrc_bias[joint.dof] :
                              command.effort + command.kp * (command.position - data.qpos[joint.qpos]) +
                                  command.kd * (command.velocity - data.qvel[joint.dof]);
    if(!std::isfinite(torque))
    {
      RCLCPP_ERROR(logger_, "Non-finite torque for %s", joint.name.c_str());
      return false;
    }
    data.qfrc_applied[joint.dof] = std::clamp(torque, joint.lower, joint.upper);
  }
  scene_->step();
  if(data.warning[mjWARN_BADQPOS].number || data.warning[mjWARN_BADQVEL].number || data.warning[mjWARN_BADQACC].number)
  {
    RCLCPP_ERROR(logger_, "MuJoCo detected unstable simulation state");
    return false;
  }
  return true;
}

bool MujocoHardware::publish_state()
{
  const auto& data = scene_->data();
  auto& frame = state_buffer_->write_buffer();
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    auto& sample = frame.joints[i];
    sample = { data.qpos[joint.qpos], data.qvel[joint.dof], data.qfrc_applied[joint.dof] };
    if(!sample.valid())
    {
      RCLCPP_ERROR(logger_, "Non-finite joint state for %s", joint.name.c_str());
      return false;
    }
  }
  frame.sequence = ++state_sequence_;
  frame.stamp = std::chrono::steady_clock::now();
  state_buffer_->publish();
  publish_mujoco_state();
  return true;
}

void MujocoHardware::publish_mujoco_state()
{
  const auto& data = scene_->data();
  auto& frame = mujoco_state_buffer_->write_buffer();
  frame.sequence = state_sequence_;
  frame.time = data.time;
  std::copy_n(data.qpos, frame.qpos.size(), frame.qpos.begin());
  std::copy_n(data.qvel, frame.qvel.size(), frame.qvel.begin());
  mujoco_state_buffer_->publish();
}

const robot_mujoco_interfaces::msg::MujocoState* MujocoHardware::try_acquire_mujoco_state() noexcept
{
  if(simulation_thread_.joinable() || !mujoco_state_buffer_ || !mujoco_state_buffer_->try_acquire())
  {
    return nullptr;
  }
  return &mujoco_state_buffer_->read_buffer();
}

void MujocoHardware::clear_commands()
{
  std::fill(command_.joints.begin(), command_.joints.end(), JointCommand{});
  std::fill(submitted_.joints.begin(), submitted_.joints.end(), JointCommand{});
}

hardware_interface::CallbackReturn MujocoHardware::stop()
{
  if(simulation_thread_.joinable())
  {
    simulation_thread_.request_stop();
    state_publisher_->stop();
    simulation_thread_.join();
    receive_state();
  }
  activation_pending_ = false;
  clear_commands();
  for(auto& joint : state_.joints)
  {
    joint.effort = 0.0;
  }
  if(scene_)
  {
    for(const auto& joint : joints_)
    {
      scene_->data().qfrc_applied[joint.dof] = 0.0;
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

}  // namespace robot_motion_hardware

PLUGINLIB_EXPORT_CLASS(robot_motion_hardware::MujocoHardware, hardware_interface::SystemInterface)
