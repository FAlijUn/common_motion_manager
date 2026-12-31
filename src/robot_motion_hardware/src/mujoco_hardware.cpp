#include <robot_mujoco_hardware/mujoco_hardware.hpp>
#include <robot_mujoco_hardware/mujoco_simulation_interface.hpp>
#include <robot_mujoco_hardware/mujoco_state_publisher.hpp>
#include <robot_mujoco_hardware/virtual_support.hpp>
#include <robot_motion_hardware/hardware_error.hpp>
#include <robot_motion_hardware/imu_publisher.hpp>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <robot_mujoco_model/mujoco_model.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <exception>
#include <sstream>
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

MujocoHardware::ImuOffsets MujocoHardware::map_imu(const std::string& frame) const
{
  const auto& model = scene_->model();
  const int site = mj_name2id(&model, mjOBJ_SITE, frame.c_str());
  const auto offset = [&](const char* suffix, mjtSensor type, int dimension) {
    const auto name = frame + suffix;
    const int id = mj_name2id(&model, mjOBJ_SENSOR, name.c_str());
    if(site < 0 || id < 0 || model.sensor_type[id] != type || model.sensor_dim[id] != dimension ||
       model.sensor_objtype[id] != mjOBJ_SITE || model.sensor_objid[id] != site)
    {
      throw_config_error("Missing or incompatible MuJoCo IMU sensor: " + name);
    }
    return model.sensor_adr[id];
  };
  return { offset("_framequat", mjSENS_FRAMEQUAT, 4), offset("_gyro", mjSENS_GYRO, 3),
           offset("_accelerometer", mjSENS_ACCELEROMETER, 3) };
}

void MujocoHardware::initialize_virtual_support(const hardware_interface::HardwareInfo& info)
{
  const auto& params = info.hardware_parameters;
  const auto enabled = params.find("virtual_support.enabled");
  if(enabled == params.end() || enabled->second == "false")
  {
    return;
  }
  if(enabled->second != "true")
  {
    throw_config_error("virtual_support.enabled must be true or false");
  }

  VirtualSupportConfig config;
  if(const auto body = params.find("virtual_support.body"); body != params.end())
  {
    config.body = body->second;
  }
  const auto number = [&](const char* key, double fallback) {
    const auto it = params.find(key);
    return it == params.end() ? fallback : parse_number(it->second, fallback);
  };
  initial_lift_height_ = number("virtual_support.initial_lift_height", 0.0);
  if(initial_lift_height_ < 0.0)
  {
    throw_config_error("virtual_support.initial_lift_height must be nonnegative");
  }
  config.max_lift_speed = number("virtual_support.max_lift_speed", config.max_lift_speed);
  config.max_force = number("virtual_support.max_force", config.max_force);
  config.max_torque = number("virtual_support.max_torque", config.max_torque);
  // The suspended G1 couples the light floating base to stiff joint drives. Integrate at
  // 0.25 ms for the default 2 ms frame without changing the command or feedback rate.
  physics_substeps_ = 8;
  scene_->set_timestep(scene_->model().opt.timestep / physics_substeps_);
  virtual_support_ = std::make_unique<VirtualSupport>(*scene_, config);
  RCLCPP_INFO(logger_, "Virtual support on %s: lift %.3f m at up to %.3f m/s", config.body.c_str(),
              initial_lift_height_, config.max_lift_speed);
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
    std::vector<std::string> imu_frames;
    if(const auto frames = info.hardware_parameters.find("imu_frames"); frames != info.hardware_parameters.end())
    {
      std::istringstream input(frames->second);
      for(std::string name; input >> name;)
      {
        imu_frames.push_back(name);
      }
    }
    if(const auto timeout = info.hardware_parameters.find("write_timeout"); timeout != info.hardware_parameters.end())
    {
      write_timeout_ = std::chrono::duration<double>(parse_number(timeout->second, 0.0));
      if(write_timeout_.count() <= 0.0)
      {
        throw_config_error("MuJoCo write_timeout must be positive");
      }
    }
    if(const auto delay = info.hardware_parameters.find("power_on_delay"); delay != info.hardware_parameters.end())
    {
      power_on_delay_ = parse_number(delay->second, 0.0);
      if(power_on_delay_ < 0.0)
      {
        throw_config_error("MuJoCo power_on_delay must be nonnegative");
      }
    }
    virtual_support_.reset();
    physics_substeps_ = 1;
    scene_ = std::make_unique<robot_mujoco_model::MujocoModel>(description, imu_frames);
    initialize_virtual_support(info);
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
    imu_offsets_.reserve(imu_frames.size());
    for(const auto& frame : imu_frames)
    {
      imu_offsets_.push_back(map_imu(frame));
    }
    std::vector<std::string> joint_names;
    joint_names.reserve(joints_.size());
    for(const auto& joint : joints_)
    {
      joint_names.push_back(joint.name);
    }
    state_ = HardwareState(joint_names);
    if(!imu_frames.empty())
    {
      const auto rate = info.hardware_parameters.find("imu_rate");
      const double hz = rate == info.hardware_parameters.end() ? 200.0 : parse_number(rate->second, 0.0);
      imu_phase_step_ = hz * scene_->model().opt.timestep;
      if(imu_phase_step_ <= 0.0 || imu_phase_step_ * physics_substeps_ > 1.0)
      {
        throw_config_error("MuJoCo imu_rate must be positive and at most the simulation frame rate");
      }
      imu_publisher_ = std::make_unique<ImuPublisher>(imu_frames);
    }
    command_ = HardwareCommand(joints_.size());
    submitted_ = HardwareCommand(joints_.size());
    state_buffer_.emplace(state_);
    command_buffer_.emplace(command_);
    robot_mujoco_interfaces::msg::MujocoState mujoco_state;
    mujoco_state.qpos.resize(scene_->model().nq);
    mujoco_state.qvel.resize(scene_->model().nv);
    mujoco_state_buffer_.emplace(mujoco_state);
    state_publisher_ = std::make_unique<MujocoStatePublisher>(*mujoco_state_buffer_);
    RCLCPP_INFO(logger_, "Loaded %zu joints with five command interfaces each, %zu IMUs, timestep=%.6f s",
                joints_.size(), imu_frames.size(), scene_->model().opt.timestep);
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
    for(const auto& state : info_.joints[i].state_interfaces)
    {
      double* value = &state_.joints.effort[i];
      if(state.name == hardware_interface::HW_IF_POSITION)
      {
        value = &state_.joints.position[i];
      }
      if(state.name == hardware_interface::HW_IF_VELOCITY)
      {
        value = &state_.joints.velocity[i];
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
  imu_phase_ = 0.0;
  if(virtual_support_ && (!virtual_support_->enable() ||
                          !virtual_support_->set_target_height(virtual_support_->height() + initial_lift_height_)))
  {
    RCLCPP_ERROR(logger_, "Failed to attach virtual support at the reset pose");
    return hardware_interface::CallbackReturn::ERROR;
  }
  failed_ = false;
  if(!publish_state() || !receive_state())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if(power_on_delay_ > 0.0)
  {
    for(auto& joint : joints_)
    {
      joint.hold.deactivate();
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
    if(!rclcpp::ok())
    {
      RCLCPP_INFO(logger_, "Shutdown requested before MuJoCo power-on");
      stop();
      return hardware_interface::CallbackReturn::FAILURE;
    }
    if(failed_ || !receive_state())
    {
      RCLCPP_ERROR(logger_, "MuJoCo stopped before power-on");
      stop();
      return hardware_interface::CallbackReturn::ERROR;
    }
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
    joint.hold.activate(scene_->data().qpos[joint.qpos]);
  }
}

hardware_interface::CallbackReturn MujocoHardware::start_simulation()
{
  try
  {
    if(virtual_support_)
    {
      simulation_interface_ = std::make_unique<MujocoSimulationInterface>();
    }
    if(imu_publisher_)
    {
      imu_publisher_->start();
    }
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
  // Preserve the scene and support target across reactivation.
  return stop(false);
}

hardware_interface::CallbackReturn MujocoHardware::on_shutdown(const rclcpp_lifecycle::State&)
{
  const auto result = stop();
  virtual_support_.reset();
  state_publisher_.reset();
  imu_publisher_.reset();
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
  return !failed_ && receive_state() ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

bool MujocoHardware::receive_state()
{
  if(!state_buffer_->try_acquire())
  {
    return true;
  }
  if(!state_.copy_values_from(state_buffer_->read_buffer()))
  {
    RCLCPP_ERROR(logger_, "MuJoCo feedback layout changed during execution");
    failed_ = true;
    return false;
  }
  return true;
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
  submitted_.stamp = std::chrono::steady_clock::now();
  publish_command();
  return hardware_interface::return_type::OK;
}

void MujocoHardware::publish_command()
{
  auto& frame = command_buffer_->write_buffer();
  std::copy(submitted_.joints.begin(), submitted_.joints.end(), frame.joints.begin());
  frame.sequence = ++submitted_.sequence;
  // A partial mode switch must not extend the lifetime of other joints' last write.
  frame.stamp = submitted_.stamp;
  command_buffer_->publish();
}

void MujocoHardware::run(std::stop_token stop_token)
{
  try
  {
    rclcpp::WallRate rate(1.0 / (scene_->model().opt.timestep * physics_substeps_));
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
        break;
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
  if(simulation_interface_)
  {
    simulation_interface_->close();
  }
}

void MujocoHardware::compute_hold_torques()
{
  const auto& model = scene_->model();
  auto& data = scene_->data();
  // Critically damped position error dynamics. Scale the gains by joint inertia below.
  constexpr double omega = 40.0;  // rad/s
  bool holding = false;
  for(const auto& joint : joints_)
  {
    if(joint.hold.mode() == HardwareMode::kHold)
    {
      holding = true;
      hold_acceleration_[joint.dof] = omega * omega * (joint.hold.position() - data.qpos[joint.qpos]) -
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
  if(simulation_interface_)
  {
    simulation_interface_->apply_pending(*virtual_support_);
  }
  // Check the producer's timestamp even if no new frame arrived. All substeps share this decision.
  command_buffer_->try_acquire();
  const auto& frame = command_buffer_->read_buffer();
  const bool fresh = frame.fresh(std::chrono::steady_clock::now(), write_timeout_);
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto& joint = joints_[i];
    joint.hold.update(scene_->data().qpos[joint.qpos], fresh ? &frame.joints[i] : nullptr);
  }
  for(int i = 0; i < physics_substeps_; ++i)
  {
    if(!physics_step(frame))
    {
      return false;
    }
    // Preserve the fractional period when the IMU rate does not divide the physics rate.
    if(imu_publisher_)
    {
      imu_phase_ += imu_phase_step_;
      if(imu_phase_ >= 1.0 - 1e-12)
      {
        imu_phase_ -= 1.0;
        publish_imus();
      }
    }
  }
  return true;
}

bool MujocoHardware::physics_step(const HardwareCommand& frame)
{
  compute_hold_torques();
  auto& data = scene_->data();
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    const auto& command = frame.joints[i];
    if(joint.hold.mode() == HardwareMode::kPassive)
    {
      data.qfrc_applied[joint.dof] = 0.0;
      continue;
    }
    const double torque = joint.hold.mode() == HardwareMode::kHold ?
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
  // The support acts on the free joint only, including during passive power-on.
  if(virtual_support_ && !virtual_support_->update())
  {
    RCLCPP_ERROR(logger_, "Invalid floating-base state or wrench in virtual support");
    return false;
  }
  scene_->step();
  if(data.warning[mjWARN_BADQPOS].number || data.warning[mjWARN_BADQVEL].number || data.warning[mjWARN_BADQACC].number)
  {
    RCLCPP_ERROR(logger_, "MuJoCo detected unstable simulation state");
    return false;
  }
  return true;
}

void MujocoHardware::publish_imus()
{
  auto& data = scene_->data();
  // mj_step samples before integration. Refresh at this IMU sample time.
  mj_forward(&scene_->model(), &data);
  const rclcpp::Time stamp(std::llround(data.time * 1e9));
  auto samples = imu_publisher_->write_buffer();
  for(std::size_t i = 0; i < imu_offsets_.size(); ++i)
  {
    const auto& offsets = imu_offsets_[i];
    const auto* q = data.sensordata + offsets.orientation;
    const auto* gyro = data.sensordata + offsets.angular_velocity;
    const auto* accel = data.sensordata + offsets.linear_acceleration;
    auto& imu = samples[i];
    const auto finite = [](double value) { return std::isfinite(value); };
    if(!std::all_of(q, q + 4, finite) || !std::all_of(gyro, gyro + 3, finite) ||
       !std::all_of(accel, accel + 3, finite))
    {
      RCLCPP_ERROR_ONCE(logger_, "Dropping non-finite IMU sample for %s", imu.header.frame_id.c_str());
      return;
    }
    imu.header.stamp = stamp;
    // MuJoCo framequat is w, x, y, z. Gyro and specific force are already in the site frame.
    imu.orientation.w = q[0];
    imu.orientation.x = q[1];
    imu.orientation.y = q[2];
    imu.orientation.z = q[3];
    imu.angular_velocity.x = gyro[0];
    imu.angular_velocity.y = gyro[1];
    imu.angular_velocity.z = gyro[2];
    imu.linear_acceleration.x = accel[0];
    imu.linear_acceleration.y = accel[1];
    imu.linear_acceleration.z = accel[2];
  }
  imu_publisher_->publish();
}

bool MujocoHardware::publish_state()
{
  const auto& data = scene_->data();
  auto& frame = state_buffer_->write_buffer();
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    const auto& joint = joints_[i];
    frame.joints.position[i] = data.qpos[joint.qpos];
    frame.joints.velocity[i] = data.qvel[joint.dof];
    frame.joints.effort[i] = data.qfrc_applied[joint.dof];
    if(!frame.valid_joint(i))
    {
      RCLCPP_ERROR(logger_, "Non-finite joint state for %s", joint.name.c_str());
      return false;
    }
  }
  frame.joints.header.stamp = rclcpp::Time(std::llround(data.time * 1e9));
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
  submitted_.stamp = {};
  std::fill(command_.joints.begin(), command_.joints.end(), JointCommand{});
  std::fill(submitted_.joints.begin(), submitted_.joints.end(), JointCommand{});
}

hardware_interface::CallbackReturn MujocoHardware::stop(bool release_support)
{
  if(simulation_thread_.joinable())
  {
    simulation_thread_.request_stop();
    state_publisher_->stop();
    simulation_thread_.join();
    receive_state();
  }
  if(imu_publisher_)
  {
    imu_publisher_->stop();
  }
  simulation_interface_.reset();
  if(virtual_support_ && release_support)
  {
    virtual_support_->release();
  }
  activation_pending_ = false;
  clear_commands();
  std::fill(state_.joints.effort.begin(), state_.joints.effort.end(), 0.0);
  if(scene_)
  {
    for(auto& joint : joints_)
    {
      joint.hold.deactivate();
      scene_->data().qfrc_applied[joint.dof] = 0.0;
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

}  // namespace robot_motion_hardware

PLUGINLIB_EXPORT_CLASS(robot_motion_hardware::MujocoHardware, hardware_interface::SystemInterface)
