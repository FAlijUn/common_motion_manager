#include <robot_mujoco_hardware/mujoco_hardware.hpp>
#include <robot_mujoco_hardware/hardware_error.hpp>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <robot_motion_mujoco/mujoco_model.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <exception>
#include <unordered_set>

namespace robot_motion_hardware
{
namespace hw = hardware_interface;
using hw::CallbackReturn;
using hw::return_type;

namespace
{
double bound(const std::string& text, double fallback)
{
  if(text.empty()) return fallback;
  double value{};
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if(result.ec != std::errc{} || result.ptr != end || !std::isfinite(value))
  {
    throw_config_error("Invalid effort bound: " + text);
  }
  return value;
}
}  // namespace

MujocoHardware::MujocoHardware() : logger_(rclcpp::get_logger("MujocoHardware"))
{
}

MujocoHardware::~MujocoHardware() = default;

MujocoHardware::Joint MujocoHardware::map_joint(const hw::ComponentInfo& joint, const urdf::Model& urdf) const
{
  const auto& model = scene_->model();
  std::unordered_set<std::string> states;
  for(const auto& state : joint.state_interfaces) states.insert(state.name);
  std::unordered_set<std::string> commands;
  for(const auto& command : joint.command_interfaces) commands.insert(command.name);
  if(joint.command_interfaces.size() != kCommandFields.size() ||
     !std::all_of(kCommandFields.begin(), kCommandFields.end(),
                  [&](const auto& field) { return commands.contains(field.name); }) ||
     joint.state_interfaces.size() != states.size() || !states.contains(hw::HW_IF_POSITION) ||
     !states.contains(hw::HW_IF_VELOCITY) || states.size() != (states.contains(hw::HW_IF_EFFORT) ? 3u : 2u))
  {
    throw_config_error("Expected position/velocity/effort/kp/kd commands and position/velocity states with optional effort: " + joint.name);
  }

  const auto source = urdf.getJoint(joint.name);
  const int id = mj_name2id(&model, mjOBJ_JOINT, joint.name.c_str());
  if(!source || source->mimic || id < 0 ||
     (model.jnt_type[id] != mjJNT_HINGE && model.jnt_type[id] != mjJNT_SLIDE))
  {
    throw_config_error("Expected an independent scalar MuJoCo joint: " + joint.name);
  }
  if(!source->limits || !std::isfinite(source->limits->effort) || source->limits->effort <= 0)
  {
    throw_config_error("Missing positive URDF effort limit: " + joint.name);
  }
  const double limit = source->limits->effort;
  const auto& command = *std::find_if(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                                     [](const auto& item) { return item.name == hw::HW_IF_EFFORT; });
  const double lower = std::max(-limit, bound(command.min, -limit));
  const double upper = std::min(limit, bound(command.max, limit));
  if(lower > 0 || upper < 0)
  {
    throw_config_error("Effort range must allow zero: " + joint.name);
  }
  // Free joints use seven position coordinates and six velocity coordinates.
  return {joint.name, model.jnt_qposadr[id], model.jnt_dofadr[id], lower, upper};
}

CallbackReturn MujocoHardware::on_init(const hw::HardwareInfo& info)
{
  if(SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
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
    robot_model_interface::RobotDescription description{{}, info.original_xml, urdf.getName()};
    if(const auto path = info.hardware_parameters.find("source_path"); path != info.hardware_parameters.end())
    {
      description.source_path = path->second;
    }
    scene_ = std::make_unique<robot_motion_mujoco::MujocoModel>(description);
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
    RCLCPP_INFO(logger_, "Loaded %zu joints with five command interfaces each, timestep=%.6f s", joints_.size(), scene_->model().opt.timestep);
    return CallbackReturn::SUCCESS;
  }
  catch(const LoggedConfigError&)
  {
    return CallbackReturn::ERROR;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "%s", error.what());
    return CallbackReturn::ERROR;
  }
}

std::vector<hw::StateInterface> MujocoHardware::export_state_interfaces()
{
  std::vector<hw::StateInterface> interfaces;
  for(std::size_t i = 0; i < joints_.size(); ++i)
  {
    auto& joint = joints_[i];
    for(const auto& state : info_.joints[i].state_interfaces)
    {
      double* value = &joint.effort;
      if(state.name == hw::HW_IF_POSITION) value = &joint.position;
      if(state.name == hw::HW_IF_VELOCITY) value = &joint.velocity;
      interfaces.emplace_back(joint.name, state.name, value);
    }
  }
  return interfaces;
}

std::vector<hw::CommandInterface> MujocoHardware::export_command_interfaces()
{
  std::vector<hw::CommandInterface> interfaces;
  interfaces.reserve(joints_.size() * kCommandFields.size());
  for(auto& joint : joints_)
  {
    for(const auto& field : kCommandFields)
    {
      interfaces.emplace_back(joint.name, field.name, &(joint.command.*field.value));
    }
  }
  return interfaces;
}

CallbackReturn MujocoHardware::on_configure(const rclcpp_lifecycle::State&)
{
  scene_->reset();
  stop();
  return sample() == return_type::OK ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

CallbackReturn MujocoHardware::on_activate(const rclcpp_lifecycle::State&)
{
  for(auto& joint : joints_) clear(joint);
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn MujocoHardware::on_deactivate(const rclcpp_lifecycle::State&)
{
  return stop();
}

CallbackReturn MujocoHardware::on_shutdown(const rclcpp_lifecycle::State&)
{
  return stop();
}

CallbackReturn MujocoHardware::on_error(const rclcpp_lifecycle::State&)
{
  return stop();
}

return_type MujocoHardware::perform_command_mode_switch(
    const std::vector<std::string>&, const std::vector<std::string>& stop_interfaces)
{
  for(auto& joint : joints_)
  {
    for(const auto& key : stop_interfaces)
    {
      const auto slash = key.rfind('/');
      if(slash == joint.name.size() && key.compare(0, slash, joint.name) == 0)
      {
        clear(joint);
        break;
      }
    }
  }
  return return_type::OK;
}

return_type MujocoHardware::read(const rclcpp::Time&, const rclcpp::Duration&)
{
  return sample();
}

return_type MujocoHardware::write(const rclcpp::Time&, const rclcpp::Duration&)
{
  if(!active_) return return_type::OK;
  auto& data = scene_->data();
  for(const auto& joint : joints_)
  {
    const auto& command = joint.command;
    const double torque = command.effort + command.kp * (command.position - data.qpos[joint.qpos]) +
                          command.kd * (command.velocity - data.qvel[joint.dof]);
    if(!command.valid() || !std::isfinite(torque))
    {
      RCLCPP_ERROR(logger_, "Invalid joint command or computed torque for %s", joint.name.c_str());
      stop();
      return return_type::ERROR;
    }
    data.qfrc_applied[joint.dof] = std::clamp(torque, joint.lower, joint.upper);
  }
  // The host owns the clock. One completed command batch advances one fixed physics step.
  scene_->step();
  if(data.warning[mjWARN_BADQPOS].number || data.warning[mjWARN_BADQVEL].number ||
     data.warning[mjWARN_BADQACC].number)
  {
    RCLCPP_ERROR(logger_, "MuJoCo detected unstable simulation state");
    stop();
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type MujocoHardware::sample()
{
  const auto& data = scene_->data();
  for(auto& joint : joints_)
  {
    joint.position = data.qpos[joint.qpos];
    joint.velocity = data.qvel[joint.dof];
    joint.effort = data.qfrc_applied[joint.dof];
    if(!std::isfinite(joint.position) || !std::isfinite(joint.velocity) || !std::isfinite(joint.effort))
    {
      RCLCPP_ERROR(logger_, "Non-finite joint state for %s", joint.name.c_str());
      stop();
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

void MujocoHardware::clear(Joint& joint)
{
  joint.command = {};
  joint.effort = 0;
  scene_->data().qfrc_applied[joint.dof] = 0;
}

CallbackReturn MujocoHardware::stop()
{
  active_ = false;
  for(auto& joint : joints_) clear(joint);
  return CallbackReturn::SUCCESS;
}

}  // namespace robot_motion_hardware

PLUGINLIB_EXPORT_CLASS(robot_motion_hardware::MujocoHardware, hardware_interface::SystemInterface)
