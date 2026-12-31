#include <robot_controller_manager/robot_controller_manager.hpp>

#include "motion_target_buffer.hpp"
#include "robot_state_buffer.hpp"

#include <hardware_interface/types/lifecycle_state_names.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/contexts/default_context.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/utilities.hpp>
#include <realtime_tools/realtime_helpers.hpp>
#include <robot_config/config_load.hpp>
#include <robot_motion_hardware/hardware_description.hpp>

#include <sched.h>

#include <algorithm>
#include <cerrno>
#include <optional>
#include <ranges>
#include <set>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace robot_controller_manager
{
namespace
{
std::vector<std::string> interface_names(controller_interface::InterfaceConfiguration config, const auto& available)
{
  switch(config.type)
  {
    case controller_interface::interface_configuration_type::INDIVIDUAL:
      return std::move(config.names);
    case controller_interface::interface_configuration_type::ALL:
      return available();
    case controller_interface::interface_configuration_type::NONE:
      return {};
  }
  throw std::invalid_argument("Unknown controller interface configuration type");
}
}  // namespace

RobotControllerManager::RobotControllerManager()
{
  // Lifecycle nodes must publish their final transitions while the ROS context is valid.
  // Only the host joins the worker. The signal handler can request a stop concurrently.
  pre_shutdown_ = rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([loop = loop_] {
    loop->stop_requested = true;
    if(loop->owner.load() == std::this_thread::get_id())
    {
      return;
    }
    auto phase = loop->phase.load();
    while(phase != LoopPhase::kStopped)
    {
      loop->phase.wait(phase);
      phase = loop->phase.load();
    }
  });
}

RobotControllerManager::~RobotControllerManager()
{
  stop();
  rclcpp::contexts::get_global_default_context()->remove_pre_shutdown_callback(pre_shutdown_);
  shutdown_resources();
}

bool RobotControllerManager::initialize(const robot_config::RobotConfig& config,
                                        const robot_model_interface::RobotModelInterface& model)
{
  if(running())
  {
    RCLCPP_ERROR(logger_, "Stop the control thread before reconfiguring it");
    return false;
  }
  if(!shutdown_resources() || !initialize_hardware(config.hardware, model))
  {
    return false;
  }
  if(!initialize_controllers(config, model))
  {
    shutdown_resources();
    return false;
  }
  config_ = config.controller_manager;
  return true;
}

bool RobotControllerManager::initialize_hardware(const robot_config::HardwareConfig& config,
                                                 const robot_model_interface::RobotModelInterface& model)
{
  try
  {
    const auto description = robot_motion_hardware::generate_hardware_description(model, config);
    // Validate the declared interfaces, leaving the hardware unconfigured.
    auto resources = std::make_unique<hardware_interface::ResourceManager>(description, true, false);
    const auto components = resources->get_components_status();
    if(components.empty())
    {
      RCLCPP_ERROR(logger_, "No hardware components loaded for '%s'", config.plugin.c_str());
      return false;
    }
    for(const auto& [name, component] : components)
    {
      if(component.state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      {
        RCLCPP_ERROR(logger_, "Hardware '%s' initialized in unexpected state '%s'", name.c_str(),
                     component.state.label().c_str());
        return false;
      }
      RCLCPP_INFO(logger_, "Loaded '%s' (%s), state=%s, command interfaces=%zu, state interfaces=%zu", name.c_str(),
                  component.class_type.c_str(), component.state.label().c_str(), component.command_interfaces.size(),
                  component.state_interfaces.size());
    }
    // The host may destroy the model before start() or a later restart.
    state_joint_names_ = model.actuated_joint_names();
    resource_manager_ = std::move(resources);
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to initialize hardware '%s': %s", config.plugin.c_str(), error.what());
    return false;
  }
}

bool RobotControllerManager::initialize_controllers(const robot_config::RobotConfig& config,
                                                    const robot_model_interface::RobotModelInterface& model)
{
  try
  {
    const auto directory = robot_config::ConfigLoad::body_config_directory(config.robot_body);
    const auto groups = robot_config::ConfigLoad::load_robot_groups(directory / "robot_groups.yaml");
    if(!controller_loader_)
    {
      controller_loader_ = std::make_unique<pluginlib::ClassLoader<controller_interface::ControllerInterface>>(
          "controller_interface", "controller_interface::ControllerInterface");
    }
    if(!chainable_controller_loader_)
    {
      chainable_controller_loader_ =
          std::make_unique<pluginlib::ClassLoader<controller_interface::ChainableControllerInterface>>(
              "controller_interface", "controller_interface::ChainableControllerInterface");
    }
    rclcpp::NodeOptions options;
    options.start_parameter_services(false).start_parameter_event_publisher(false).use_global_arguments(false);
    for(const auto& [name, group] : groups.groups)
    {
      auto settings = robot_config::ConfigLoad::load_controller_config(
          group.controller, directory / "joint_command_controller_config.yaml");
      if(group.optional && std::none_of(settings.joints.begin(), settings.joints.end(), [&](const auto& joint) {
           return model.urdf_model().getJoint(joint) != nullptr;
         }))
      {
        RCLCPP_INFO(logger_, "Skipping optional group '%s' absent from the model", name.c_str());
        continue;
      }
      for(const auto& joint : settings.joints)
      {
        if(!model.urdf_model().getJoint(joint) || !resource_manager_->command_interface_exists(joint + "/position"))
        {
          RCLCPP_ERROR(logger_, "Group '%s' requires missing or non-actuated joint '%s'", name.c_str(), joint.c_str());
          return false;
        }
      }

      const bool regular = controller_loader_->isClassAvailable(group.plugin);
      const bool chainable = chainable_controller_loader_->isClassAvailable(group.plugin);
      if(regular == chainable)
      {
        RCLCPP_ERROR(logger_, "Controller '%s' plugin '%s' is %s", group.controller.c_str(), group.plugin.c_str(),
                     regular ? "registered under both controller base classes" : "not registered");
        return false;
      }
      ControllerInfo info{ group.controller, group.plugin };
      auto& controller = info.controller;
      if(chainable)
      {
        controller = chainable_controller_loader_->createSharedInstance(info.plugin);
      }
      else
      {
        controller = controller_loader_->createSharedInstance(info.plugin);
      }
      if(controller->init(group.controller, "", options) != controller_interface::return_type::OK ||
         controller->get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      {
        RCLCPP_ERROR(logger_, "Failed to initialize controller '%s' (%s)", group.controller.c_str(),
                     group.plugin.c_str());
        return false;
      }
      RCLCPP_INFO(logger_, "Loaded controller '%s' (%s), group=%s, joints=%zu, state=%s", group.controller.c_str(),
                  group.plugin.c_str(), name.c_str(), settings.joints.size(), controller->get_state().label().c_str());
      if(info.plugin == "robot_controllers/JointCommandController")
      {
        info.target_joints = std::move(settings.joints);
        info.command_timeout = settings.command_timeout;
        info.supports_ruckig = settings.trajectory.has_ruckig_limits();
        info.jtc_duration = settings.trajectory.duration;
      }
      controllers_.emplace(group.controller, std::move(info));
      if(group.activate_on_start)
      {
        initial_active_controllers_.push_back(group.controller);
      }
    }
    if(controllers_.empty())
    {
      RCLCPP_ERROR(logger_, "No controller groups matched robot '%s'", config.robot_body.c_str());
      return false;
    }
    // Append consumers after their providers. The update loop runs this order in reverse.
    for(const auto& [name, route] : groups.passthrough_controllers)
    {
      ControllerInfo info{ name, route.plugin };
      for(const auto& target : route.controllers)
      {
        if(std::find(initial_active_controllers_.begin(), initial_active_controllers_.end(), target) ==
           initial_active_controllers_.end())
        {
          continue;  // Not assembled or disabled by activate_on_start.
        }
        if(controllers_.at(target).target_joints.empty())
        {
          throw std::invalid_argument("Unsupported pass-through target: " + target);
        }
        info.forwarded_controllers.push_back(target);
      }
      if(info.forwarded_controllers.empty())
      {
        continue;
      }
      info.controller = controller_loader_->createSharedInstance(info.plugin);
      if(!dynamic_cast<robot_common::MotionTargetConsumer*>(info.controller.get()) ||
         info.controller->init(name, "", options) != controller_interface::return_type::OK ||
         info.controller->get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      {
        throw std::runtime_error("Failed to initialize pass-through controller " + name + " (" + route.plugin + ")");
      }
      RCLCPP_INFO(logger_, "Loaded '%s' (%s), downstream controllers=%zu", name.c_str(), route.plugin.c_str(),
                  info.forwarded_controllers.size());
      controllers_.emplace(name, std::move(info));
      initial_active_controllers_.push_back(name);
    }
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to initialize controllers for '%s': %s", config.robot_body.c_str(), error.what());
    return false;
  }
}

bool RobotControllerManager::activate_hardware()
{
  // ResourceManager configures unconfigured components on the way to ACTIVE.
  rclcpp_lifecycle::State active(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                 hardware_interface::lifecycle_state_names::ACTIVE);
  for(const auto& [name, component] : resource_manager_->get_components_status())
  {
    if(resource_manager_->set_component_state(name, active) != hardware_interface::return_type::OK)
    {
      if(rclcpp::ok())
      {
        RCLCPP_ERROR(logger_, "Failed to activate hardware '%s' from %s", name.c_str(), component.state.label().c_str());
      }
      return false;
    }
  }
  return true;
}

bool RobotControllerManager::configure_controllers()
{
  for(const auto& [name, info] : controllers_)
  {
    const auto& controller = info.controller;
    const auto& state = controller->get_state();
    if(state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      continue;
    }
    if(state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
    {
      RCLCPP_ERROR(logger_, "Cannot configure controller '%s' from state '%s'", name.c_str(), state.label().c_str());
      return false;
    }
    const auto& configured = controller->configure();
    if(configured.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      RCLCPP_ERROR(logger_, "Failed to configure controller '%s', state=%s", name.c_str(), configured.label().c_str());
      return false;
    }
    RCLCPP_INFO(logger_, "Configured controller '%s', state=%s", name.c_str(), configured.label().c_str());
  }
  return true;
}

void RobotControllerManager::connect_motion_targets()
{
  std::set<std::string> routed;
  for(const auto& name : initial_active_controllers_)
  {
    const auto& downstream = controllers_.at(name).forwarded_controllers;
    routed.insert(downstream.begin(), downstream.end());
  }

  // Preserve the existing task-side layout order, independent of the pass-through instances.
  std::vector<ControllerInfo*> targets;
  for(const auto& name : initial_active_controllers_)
  {
    if(routed.contains(name))
    {
      targets.push_back(&controllers_.at(name));
    }
  }
  motion_targets_ = std::make_shared<MotionTargetBuffer>(targets);
  for(const auto& name : initial_active_controllers_)
  {
    auto& info = controllers_.at(name);
    if(!info.forwarded_controllers.empty())
    {
      auto& consumer = dynamic_cast<robot_common::MotionTargetConsumer&>(*info.controller);
      consumer.connect_motion_targets(motion_targets_, info.forwarded_controllers);
    }
  }
}

bool RobotControllerManager::activate_controller(ControllerInfo& info, InterfaceNames* requested)
{
  const auto& controller = info.controller;
  const auto& state = controller->get_state();
  if(state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    return true;
  }
  if(state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    RCLCPP_ERROR(logger_, "Cannot activate controller '%s' from state '%s'", info.name.c_str(), state.label().c_str());
    return false;
  }
  if(controller->is_chainable() && (info.reference_interfaces.empty() || !controller->is_in_chained_mode()))
  {
    RCLCPP_ERROR(logger_, "Register chained references before activating '%s'", info.name.c_str());
    return false;
  }

  const bool already_assigned = info.has_assigned_interfaces();
  if(!already_assigned)
  {
    const bool assigned = requested ? assign_interfaces(info, std::move(requested->commands), std::move(requested->states))
                                    : assign_interfaces(info);
    if(!assigned)
    {
      return false;
    }
  }
  return activate_assigned_controller(info, already_assigned);
}

bool RobotControllerManager::activate_assigned_controller(ControllerInfo& info, bool keep_loans_on_failure)
{
  const auto& controller = info.controller;
  try
  {
    // Allocate the entry before transitioning so an allocation failure cannot leave an untracked active controller.
    active_controllers_.push_back(&info);
    const auto& result = controller->get_node()->activate();
    if(result.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      if(!info.reference_interfaces.empty())
      {
        resource_manager_->make_controller_reference_interfaces_available(info.name);
      }
      RCLCPP_INFO(logger_, "Activated controller '%s'", info.name.c_str());
      return true;
    }
    RCLCPP_ERROR(logger_, "Failed to activate controller '%s', state=%s", info.name.c_str(), result.label().c_str());
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to activate controller '%s': %s", info.name.c_str(), error.what());
  }

  const auto current = controller->get_state().id();
  if(current == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    // Activation completed, but publishing the references failed.
    deactivate_controller(info);
    return false;
  }
  std::erase(active_controllers_, &info);
  if(!keep_loans_on_failure || current != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    release_interfaces(info);
  }
  if(current != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    // Error recovery can discard the storage backing the registered handles.
    unregister_reference_interfaces(info);
  }
  return false;
}

bool RobotControllerManager::deactivate_controller(ControllerInfo& info)
{
  const auto& controller = info.controller;
  const auto& state = controller->get_state();
  if(state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    return true;
  }
  if(state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    RCLCPP_ERROR(logger_, "Cannot deactivate controller '%s' from state '%s'", info.name.c_str(), state.label().c_str());
    return false;
  }

  bool withdrawn = false;
  try
  {
    if(!info.reference_interfaces.empty())
    {
      if(!resource_manager_->try_make_controller_reference_interfaces_unavailable(info.name))
      {
        RCLCPP_ERROR(logger_, "Cannot deactivate controller '%s' while its references are claimed", info.name.c_str());
        return false;
      }
      withdrawn = true;
    }
    // on_deactivate() still needs the loans to reset its outputs.
    const auto& result = controller->get_node()->deactivate();
    if(result.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      std::erase(active_controllers_, &info);
      release_interfaces(info);
      RCLCPP_INFO(logger_, "Deactivated controller '%s'", info.name.c_str());
      return true;
    }
    RCLCPP_ERROR(logger_, "Failed to deactivate controller '%s', state=%s", info.name.c_str(), result.label().c_str());
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to deactivate controller '%s': %s", info.name.c_str(), error.what());
  }

  const auto current = controller->get_state().id();
  if(current == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
  {
    if(withdrawn)
    {
      try
      {
        resource_manager_->make_controller_reference_interfaces_available(info.name);
      }
      catch(const std::exception& error)
      {
        RCLCPP_ERROR(logger_, "Failed to restore references for '%s': %s", info.name.c_str(), error.what());
      }
    }
    return false;
  }
  std::erase(active_controllers_, &info);
  release_interfaces(info);
  if(current != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
  {
    unregister_reference_interfaces(info);
  }
  return false;
}

bool RobotControllerManager::activate_controllers(const std::vector<std::string>& names)
{
  return set_controllers_active(names, true);
}

bool RobotControllerManager::deactivate_controllers(const std::vector<std::string>& names)
{
  return set_controllers_active(names, false);
}

bool RobotControllerManager::set_controllers_active(const std::vector<std::string>& names, bool active)
{
  if(names.empty())
  {
    return true;
  }
  ControllerSwitchRequest request;
  if(active)
  {
    request.activate = names;
  }
  else
  {
    // Preserve the existing reverse order for independent controllers in a stop batch.
    request.deactivate.assign(names.rbegin(), names.rend());
  }
  ControllerSwitchPlan plan;
  std::string error;
  if(!build_switch_order(request, plan, error))
  {
    RCLCPP_ERROR(logger_, "%s", error.c_str());
    return false;
  }

  return execute_switch_plan(plan) == SwitchState::kSucceeded;
}

RobotControllerManager::SwitchState RobotControllerManager::execute_switch_plan(ControllerSwitchPlan& plan)
{
  for(std::size_t i = 0; i < plan.steps.size(); ++i)
  {
    auto& step = plan.steps[i];
    auto& info = *step.info;
    auto* requested = step.requested ? &*step.requested : nullptr;
    if(step.activate ? activate_controller(info, requested) : deactivate_controller(info))
    {
      continue;
    }

    RCLCPP_ERROR(logger_, "Controller %s failed at '%s', rolling back %zu controller(s)",
                 step.activate ? "activation" : "deactivation", info.name.c_str(), i);
    // The failed transition must also have left its original loans and lifecycle state intact.
    const auto expected = step.activate ? lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE
                                        : lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    bool restored = info.controller->get_state().id() == expected &&
                    info.command_interfaces == step.original.commands && info.state_interfaces == step.original.states;
    if(!step.activate && restored)
    {
      restored = std::ranges::all_of(info.reference_interfaces, [this](const auto& key) {
        return resource_manager_->command_interface_is_available(key);
      });
    }
    while(i > 0)
    {
      auto& done = plan.steps[--i];
      auto& original = done.original;
      // Return new loans before reactivating the previous writers, providers first.
      bool ok = done.activate ? deactivate_controller(*done.info) : activate_controller(*done.info, &original);
      if(ok && done.activate && (!original.commands.empty() || !original.states.empty()))
      {
        ok = assign_interfaces(*done.info, std::move(original.commands), std::move(original.states));
      }
      if(!ok)
      {
        restored = false;
        RCLCPP_ERROR(logger_, "Failed to roll back controller '%s', state=%s", done.info->name.c_str(),
                     done.info->controller->get_state().label().c_str());
      }
    }
    if(!restored)
    {
      return SwitchState::kRollbackFailed;
    }
    // Reactivation appends entries. Restore the relative order of untouched controllers as well.
    active_controllers_ = plan.previous_active_controllers;
    return step.activate ? SwitchState::kActivationFailed : SwitchState::kDeactivationFailed;
  }
  // The lifecycle helpers erase stopped instances and append providers before consumers.
  return active_controllers_ == plan.next_active_controllers ? SwitchState::kSucceeded : SwitchState::kRollbackFailed;
}

bool RobotControllerManager::register_reference_interfaces(ControllerInfo& info)
{
  const auto& controller = info.controller;
  if(!controller->is_chainable() || !info.reference_interfaces.empty())
  {
    return true;
  }

  const bool was_chained = controller->is_in_chained_mode();
  try
  {
    if(!was_chained && !controller->set_chained_mode(true))
    {
      throw std::runtime_error("Controller rejected chained mode");
    }
    auto references = controller->export_reference_interfaces();
    if(references.empty())
    {
      throw std::runtime_error("Controller exported no reference interfaces");
    }
    // Hardware commands and controller references share the same key space.
    std::set<std::string> keys;
    std::vector<std::string> names;
    names.reserve(references.size());
    for(const auto& reference : references)
    {
      const auto key = reference.get_name();
      if(!reference || reference.get_interface_name().empty() || !keys.insert(key).second ||
         resource_manager_->command_interface_exists(key))
      {
        throw std::runtime_error("Invalid or duplicate reference interface '" + key + "'");
      }
      names.push_back(key);
    }
    resource_manager_->import_controller_reference_interfaces(info.name, references);
    info.reference_interfaces = std::move(names);
    RCLCPP_INFO(logger_, "Registered %zu reference interfaces for '%s'", references.size(), info.name.c_str());
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to register reference interfaces for '%s': %s", info.name.c_str(), error.what());
    if(!was_chained)
    {
      unregister_reference_interfaces(info);
    }
    return false;
  }
}

bool RobotControllerManager::unregister_reference_interfaces(ControllerInfo& info) noexcept
{
  const auto& controller = info.controller;
  try
  {
    if(controller->get_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      RCLCPP_ERROR(logger_, "Cannot unregister references for active controller '%s'", info.name.c_str());
      return false;
    }
    if(!info.reference_interfaces.empty())
    {
      resource_manager_->remove_controller_reference_interfaces(info.name);
      info.reference_interfaces.clear();
    }
    if(controller->is_in_chained_mode() && !controller->set_chained_mode(false))
    {
      RCLCPP_ERROR(logger_, "Failed to leave chained mode for '%s'", info.name.c_str());
      return false;
    }
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to unregister reference interfaces for '%s': %s", info.name.c_str(), error.what());
    return false;
  }
}

bool RobotControllerManager::assign_interfaces(ControllerInfo& info)
{
  if(info.has_assigned_interfaces())
  {
    return true;
  }

  const auto& controller = info.controller;
  try
  {
    auto command_names = interface_names(controller->command_interface_configuration(),
                                         [this] { return resource_manager_->available_command_interfaces(); });
    auto state_names = interface_names(controller->state_interface_configuration(),
                                       [this] { return resource_manager_->available_state_interfaces(); });
    return assign_interfaces(info, std::move(command_names), std::move(state_names));
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to resolve interfaces for controller '%s': %s", info.name.c_str(), error.what());
    return false;
  }
}

bool RobotControllerManager::assign_interfaces(ControllerInfo& info, std::vector<std::string> command_names,
                                               std::vector<std::string> state_names)
{
  try
  {
    // Keep loans local until both lists are complete, preserving the controller's order.
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    commands.reserve(command_names.size());
    states.reserve(state_names.size());
    for(const auto& key : command_names)
    {
      commands.push_back(resource_manager_->claim_command_interface(key));
    }
    for(const auto& key : state_names)
    {
      states.push_back(resource_manager_->claim_state_interface(key));
    }
    info.controller->assign_interfaces(std::move(commands), std::move(states));
    info.command_interfaces = std::move(command_names);
    info.state_interfaces = std::move(state_names);
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Failed to assign interfaces to controller '%s': %s", info.name.c_str(), error.what());
    return false;
  }
}

void RobotControllerManager::release_interfaces(ControllerInfo& info) noexcept
{
  info.controller->release_interfaces();
  info.command_interfaces.clear();
  info.state_interfaces.clear();
}

bool RobotControllerManager::register_reference_interfaces()
{
  std::vector<ControllerInfo*> registered;
  registered.reserve(controllers_.size());
  for(auto& [name, info] : controllers_)
  {
    if(!info.reference_interfaces.empty())
    {
      continue;
    }
    if(!register_reference_interfaces(info))
    {
      for(auto it = registered.rbegin(); it != registered.rend(); ++it)
      {
        unregister_reference_interfaces(**it);
      }
      return false;
    }
    if(!info.reference_interfaces.empty())
    {
      registered.push_back(&info);
    }
  }
  return true;
}

bool RobotControllerManager::unregister_reference_interfaces() noexcept
{
  bool success = true;
  for(auto& [name, info] : controllers_)
  {
    if(!unregister_reference_interfaces(info))
    {
      success = false;
    }
  }
  return success;
}

bool RobotControllerManager::assign_interfaces()
{
  std::vector<ControllerInfo*> assigned;
  assigned.reserve(controllers_.size());
  for(auto& [name, info] : controllers_)
  {
    if(info.has_assigned_interfaces())
    {
      continue;
    }
    if(!assign_interfaces(info))
    {
      for(auto it = assigned.rbegin(); it != assigned.rend(); ++it)
      {
        release_interfaces(**it);
      }
      return false;
    }
    assigned.push_back(&info);
  }
  return true;
}

void RobotControllerManager::stop_components() noexcept
{
  // Pair with the stop check after reserving kPreparing. Either the producer sees stop
  // or teardown sees its reservation and waits before changing lifecycle states.
  loop_->stop_requested = true;
  auto state = switch_slot_.state.load();
  while(state == SwitchState::kPreparing)
  {
    switch_slot_.state.wait(state);
    state = switch_slot_.state.load();
  }
  if(state == SwitchState::kPending || state == SwitchState::kExecuting)
  {
    switch_slot_.state.store(SwitchState::kStopped, std::memory_order_release);
  }
  if(robot_state_)
  {
    robot_state_->close();
  }
  if(motion_targets_)
  {
    motion_targets_->close();
  }
  // Unlike a switch, stopping must never reactivate controllers on a later failure.
  // Successful deactivation erases only the current entry, leaving earlier indices intact.
  for(std::size_t i = active_controllers_.size(); i > 0; --i)
  {
    try
    {
      auto& info = *active_controllers_[i - 1];
      if(!deactivate_controller(info))
      {
        RCLCPP_ERROR(logger_, "Failed to stop controller '%s', state=%s", info.name.c_str(),
                     info.controller->get_state().label().c_str());
      }
    }
    catch(const std::exception& error)
    {
      RCLCPP_ERROR(logger_, "Controller stop failed: %s", error.what());
    }
  }
  deactivate_hardware();
  loop_->owner = std::thread::id{};
  loop_->phase = LoopPhase::kStopped;
  loop_->phase.notify_all();
}

void RobotControllerManager::deactivate_hardware() noexcept
{
  try
  {
    rclcpp_lifecycle::State inactive(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                     hardware_interface::lifecycle_state_names::INACTIVE);
    for(const auto& [name, component] : resource_manager_->get_components_status())
    {
      // Targeting INACTIVE on an unconfigured component would configure it.
      if(component.state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        continue;
      }
      if(resource_manager_->set_component_state(name, inactive) != hardware_interface::return_type::OK)
      {
        RCLCPP_ERROR(logger_, "Failed to deactivate hardware '%s'", name.c_str());
        shutdown_resources();
        return;
      }
    }
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Hardware deactivation failed: %s", error.what());
    shutdown_resources();
  }
}

bool RobotControllerManager::shutdown_resources() noexcept
{
  if(!active_controllers_.empty())
  {
    RCLCPP_ERROR(logger_, "Cannot release resources while controllers remain active. Retry stop() first");
    return false;
  }
  // The exported handles point into storage owned by the controller instances.
  if(!unregister_reference_interfaces())
  {
    return false;
  }
  initial_active_controllers_.clear();
  switch_slot_.plan = {};
  controllers_.clear();
  state_joint_names_.clear();
  auto resources = std::move(resource_manager_);
  if(!resources)
  {
    return true;
  }
  try
  {
    if(resources->shutdown_components())
    {
      return true;
    }
    RCLCPP_ERROR(logger_, "Failed to shut down hardware components");
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Hardware shutdown failed: %s", error.what());
  }
  return false;
}

bool RobotControllerManager::validate_switch_request(const ControllerSwitchRequest& request, std::string& error) const
{
  error.clear();
  if(request.activate.empty() && request.deactivate.empty())
  {
    error = "Controller switch request is empty";
    return false;
  }

  std::map<std::string_view, bool> requested;
  const auto validate = [&](const std::vector<std::string>& names, bool activate) {
    for(const auto& name : names)
    {
      if(name.empty())
      {
        error = "Controller name cannot be empty";
        return false;
      }
      const auto [entry, inserted] = requested.emplace(name, activate);
      if(!inserted)
      {
        if(entry->second != activate)
        {
          error = "Controller '" + name + "' appears in both activate and deactivate";
        }
        else
        {
          error = "Duplicate controller '" + name + "' in " + (activate ? "activate" : "deactivate");
        }
        return false;
      }
      const auto it = controllers_.find(name);
      if(it == controllers_.end())
      {
        error = "Unknown controller '" + name + "'";
        return false;
      }
      // Both stable states are valid, including requests already at their target state.
      const auto& state = it->second.controller->get_state();
      if(state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE &&
         state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
      {
        error = "Cannot switch controller '" + name + "' from state '" + state.label() + "'";
        return false;
      }
    }
    return true;
  };
  return validate(request.activate, true) && validate(request.deactivate, false);
}

bool RobotControllerManager::prepare_switch_plan(const ControllerSwitchRequest& request, ControllerSwitchPlan& plan,
                                                 std::string& error)
{
  if(!build_switch_order(request, plan, error) || !validate_switch_interfaces(plan, error))
  {
    plan = {};
    return false;
  }
  return true;
}

bool RobotControllerManager::validate_switch_interfaces(ControllerSwitchPlan& plan, std::string& error) const
{
  if(plan.activate.empty() && plan.deactivate.empty())
  {
    return true;
  }
  // Preserve actual loans, including preassigned inactive controllers. Resolving ALL again
  // could add references that only became available after the original assignment.
  std::map<std::string, std::string> owners;
  for(const auto& [name, info] : controllers_)
  {
    for(const auto& key : info.command_interfaces)
    {
      owners.emplace(key, name);
    }
  }
  for(const auto* info : plan.deactivate)
  {
    for(const auto& key : info->command_interfaces)
    {
      owners.at(key).clear();  // This loan will be returned before any activation.
    }
  }

  const auto owner_of = [&](const std::string& key) -> std::string {
    const auto it = owners.find(key);
    if(it != owners.end())
    {
      return it->second;
    }
    return resource_manager_->command_interface_is_claimed(key) ? "<external>" : "";
  };

  auto available = resource_manager_->available_command_interfaces();
  for(const auto* info : plan.deactivate)
  {
    for(const auto& key : info->reference_interfaces)
    {
      if(const auto owner = owner_of(key); !owner.empty())
      {
        error = "Cannot deactivate '" + info->name + "': reference '" + key + "' is still claimed by '" + owner + "'";
        return false;
      }
      std::erase(available, key);
    }
  }

  const auto available_states = resource_manager_->available_state_interfaces();
  for(auto& step : plan.steps)
  {
    if(!step.activate)
    {
      continue;
    }
    const auto* info = step.info;
    auto& [commands, states] = step.requested.emplace();
    if(!info->has_assigned_interfaces())
    {
      try
      {
        commands = interface_names(plan.command_configs.at(info), [&] { return available; });
        states = interface_names(info->controller->state_interface_configuration(), [&] { return available_states; });
      }
      catch(const std::exception& exception)
      {
        error = "Cannot resolve interfaces for '" + info->name + "': " + exception.what();
        return false;
      }
    }
    for(const auto& key : commands)
    {
      if(std::ranges::find(available, key) == available.end())
      {
        error = "Command interface '" + key + "' unavailable for '" + info->name + "'";
        return false;
      }
      if(const auto owner = owner_of(key); !owner.empty())
      {
        error = "Command interface '" + key + "' requested by '" + info->name + "' already claimed by '" + owner + "'";
        return false;
      }
      owners[key] = info->name;
    }
    // Feedback can be shared. Only availability matters for state interfaces.
    for(const auto& key : states)
    {
      if(std::ranges::find(available_states, key) == available_states.end())
      {
        error = "State interface '" + key + "' unavailable for '" + info->name + "'";
        return false;
      }
    }
    // A provider opens its references only after its own interfaces have been assigned.
    available.insert(available.end(), info->reference_interfaces.begin(), info->reference_interfaces.end());
  }
  return true;
}

ControllerSwitchResult RobotControllerManager::switch_controllers(const ControllerSwitchRequest& request)
{
  if(!running() || loop_->stop_requested.load())
  {
    return { 0, ControllerSwitchStatus::kFailed, "Controller manager is not running" };
  }
  auto previous = switch_slot_.state.load(std::memory_order_acquire);
  if(previous == SwitchState::kPreparing || previous == SwitchState::kPending || previous == SwitchState::kExecuting ||
     !switch_slot_.state.compare_exchange_strong(previous, SwitchState::kPreparing))
  {
    return { 0, ControllerSwitchStatus::kFailed, "Another controller switch is in progress" };
  }
  // Restore the previous result on every rejection, including exceptions from plugin code.
  struct Reservation
  {
    SwitchSlot& slot;
    SwitchState outcome;
    ~Reservation()
    {
      slot.state.store(outcome, std::memory_order_release);
      slot.state.notify_all();
    }
  } reservation{ switch_slot_, previous };

  if(loop_->stop_requested.load() || !running())
  {
    return { 0, ControllerSwitchStatus::kFailed, "Controller manager is stopping" };
  }
  std::string error;
  if(!prepare_switch_plan(request, switch_slot_.plan, error))
  {
    return { 0, ControllerSwitchStatus::kFailed, std::move(error) };
  }
  if(loop_->stop_requested.load())
  {
    return { 0, ControllerSwitchStatus::kFailed, "Controller manager is stopping" };
  }
  auto id = switch_slot_.request_id.load(std::memory_order_relaxed) + 1;
  if(id == 0)
  {
    ++id;
  }
  switch_slot_.request_id.store(id, std::memory_order_release);
  reservation.outcome = SwitchState::kPending;
  return { id, ControllerSwitchStatus::kPending, {} };
}

std::optional<ControllerSwitchResult> RobotControllerManager::switch_result(std::uint64_t request_id) const
{
  if(request_id == 0 || request_id != switch_slot_.request_id.load(std::memory_order_acquire))
  {
    return std::nullopt;
  }
  const auto state = switch_slot_.state.load(std::memory_order_acquire);
  if(request_id != switch_slot_.request_id.load(std::memory_order_acquire))
  {
    return std::nullopt;
  }
  switch(state)
  {
    case SwitchState::kPending:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kPending, {} };
    case SwitchState::kExecuting:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kRunning, {} };
    case SwitchState::kSucceeded:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kSucceeded, {} };
    case SwitchState::kActivationFailed:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kFailed,
                                     "Controller activation failed, previous controllers restored" };
    case SwitchState::kDeactivationFailed:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kFailed,
                                     "Controller deactivation failed, previous controllers restored" };
    case SwitchState::kRollbackFailed:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kFailed,
                                     "Controller switch could not restore the previous state, stopping control loop" };
    case SwitchState::kStopped:
      return ControllerSwitchResult{ request_id, ControllerSwitchStatus::kFailed,
                                     "Controller manager stopped before completing the switch" };
    case SwitchState::kIdle:
    case SwitchState::kPreparing:
      break;
  }
  return std::nullopt;
}

void RobotControllerManager::process_switch_request() noexcept
{
  if(switch_slot_.state.load(std::memory_order_relaxed) != SwitchState::kPending)
  {
    return;
  }
  if(loop_->stop_requested.load())
  {
    return;  // Teardown will finish this request as stopped.
  }
  auto pending = SwitchState::kPending;
  if(!switch_slot_.state.compare_exchange_strong(pending, SwitchState::kExecuting, std::memory_order_acquire))
  {
    return;
  }
  auto outcome = SwitchState::kRollbackFailed;
  try
  {
    outcome = execute_switch_plan(switch_slot_.plan);
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger_, "Unexpected controller switch failure: %s", error.what());
  }
  catch(...)
  {
    RCLCPP_ERROR(logger_, "Unexpected controller switch failure");
  }
  if(outcome == SwitchState::kRollbackFailed)
  {
    RCLCPP_ERROR(logger_, "Controller state is inconsistent after switch, stopping control loop");
    loop_->stop_requested = true;
  }
  switch_slot_.state.store(outcome, std::memory_order_release);
}

std::shared_ptr<robot_common::MotionTargetPublisher> RobotControllerManager::motion_targets() const
{
  return running() ? motion_targets_ : nullptr;
}

std::shared_ptr<robot_common::RobotStateReader> RobotControllerManager::robot_state() const
{
  return running() ? robot_state_ : nullptr;
}

bool RobotControllerManager::start()
{
  if(running() || !resource_manager_ || !rclcpp::ok())
  {
    RCLCPP_ERROR(logger_, "Starting requires an initialized, stopped manager and an active ROS context");
    return false;
  }
  // A ROS shutdown can end the previous loop before the host calls stop().
  if(control_thread_.joinable())
  {
    control_thread_.join();
  }
  if(!active_controllers_.empty())
  {
    RCLCPP_ERROR(logger_, "Cannot restart while controllers remain active. Retry stop() first");
    return false;
  }
  loop_->stop_requested = false;
  loop_->owner = std::this_thread::get_id();
  try
  {
    // A driver may wait for an external start signal until its ROS context shuts down.
    // Only controller transitions need the pre-shutdown callback to keep that context alive.
    const bool hardware_ready = rclcpp::ok() && activate_hardware();
    loop_->phase = LoopPhase::kStarting;
    if(!hardware_ready || loop_->stop_requested.load() || !rclcpp::ok() ||
       !configure_controllers() || !register_reference_interfaces())
    {
      stop_components();
      return false;
    }
    active_controllers_.reserve(controllers_.size());
    connect_motion_targets();
    if(loop_->stop_requested.load() || !activate_controllers(initial_active_controllers_) || loop_->stop_requested.load())
    {
      stop_components();
      return false;
    }
    robot_state_ = std::make_shared<RobotStateBuffer>(*resource_manager_, state_joint_names_);
    // The host may call shutdown immediately after start(), before the worker has run.
    loop_->owner = std::thread::id{};
    loop_->phase = LoopPhase::kRunning;
    control_thread_ = std::thread([this] {
      loop_->owner = std::this_thread::get_id();
      try
      {
        run();
      }
      catch(const std::exception& error)
      {
        RCLCPP_ERROR(logger_, "Control loop failed: %s", error.what());
      }
      catch(...)
      {
        RCLCPP_ERROR(logger_, "Control loop failed with an unknown exception");
      }
      // A hardware fault can end the loop without a host call to stop().
      stop_components();
    });
  }
  catch(const std::exception& error)
  {
    stop_components();
    RCLCPP_ERROR(logger_, "Failed to start control loop: %s", error.what());
    return false;
  }
  return true;
}

void RobotControllerManager::stop()
{
  if(control_thread_.joinable())
  {
    loop_->stop_requested = true;
    control_thread_.join();
  }
  else if(!active_controllers_.empty())
  {
    // Retry a rejected deactivation after the outstanding reference loans have been returned.
    stop_components();
  }
}

void RobotControllerManager::run()
{
  const int priority = config_.thread_priority;
  const char* policy = priority == 0 ? "SCHED_OTHER" : "SCHED_FIFO";
  const sched_param normal{};
  const bool configured =
      priority == 0 ? sched_setscheduler(0, SCHED_OTHER, &normal) == 0 : realtime_tools::configure_sched_fifo(priority);
  if(configured)
  {
    RCLCPP_INFO(logger_, "Control thread at %.3f Hz using %s with priority %d", config_.update_rate, policy, priority);
  }
  else
  {
    const int error = errno;
    RCLCPP_WARN(logger_, "Cannot set %s priority %d: %s. Continuing with inherited scheduling at %.3f Hz.", policy,
                priority, std::generic_category().message(error).c_str(), config_.update_rate);
  }

  rclcpp::Clock clock(RCL_STEADY_TIME);
  rclcpp::WallRate rate(config_.update_rate);
  std::optional<rclcpp::Time> previous_time;
  while(!loop_->stop_requested.load() && rclcpp::ok())
  {
    const auto time = clock.now();
    const auto period = previous_time ? time - *previous_time : rclcpp::Duration(rate.period());
    previous_time = time;

    if(!read(time, period))
    {
      return;
    }
    process_switch_request();
    if(loop_->stop_requested.load() || !update(time, period) || !write(time, period))
    {
      return;
    }
    rate.sleep();
  }
}

bool RobotControllerManager::read(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  const auto status = resource_manager_->read(time, period);
  if(!status.ok)
  {
    return handle_hardware_error(HardwareOperation::kRead, status) != HardwareErrorAction::kStop;
  }
  robot_state_->publish();
  return true;
}

bool RobotControllerManager::update(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  motion_targets_->acquire_pending();
  // Providers activate first. Update their consumers first to propagate references in this cycle.
  for(const auto* info : active_controllers_ | std::views::reverse)
  {
    try
    {
      if(info->controller->update(time, period) != controller_interface::return_type::OK)
      {
        RCLCPP_ERROR(logger_, "Controller '%s' update failed, stopping control loop", info->name.c_str());
        return false;
      }
    }
    catch(const std::exception& error)
    {
      RCLCPP_ERROR(logger_, "Controller '%s' update threw: %s", info->name.c_str(), error.what());
      return false;
    }
    catch(...)
    {
      RCLCPP_ERROR(logger_, "Controller '%s' update threw an unknown exception", info->name.c_str());
      return false;
    }
  }
  return true;
}

bool RobotControllerManager::write(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  const auto status = resource_manager_->write(time, period);
  return status.ok || handle_hardware_error(HardwareOperation::kWrite, status) != HardwareErrorAction::kStop;
}

RobotControllerManager::HardwareErrorAction
RobotControllerManager::handle_hardware_error(HardwareOperation operation,
                                              const hardware_interface::HardwareReadWriteStatus& status) const
{
  const char* stage = operation == HardwareOperation::kRead ? "read" : "write";
  if(status.failed_hardware_names.empty())
  {
    RCLCPP_ERROR(logger_, "Hardware %s failed, stopping control loop", stage);
  }
  for(const auto& name : status.failed_hardware_names)
  {
    RCLCPP_ERROR(logger_, "Hardware '%s' %s failed, stopping control loop", name.c_str(), stage);
  }
  return HardwareErrorAction::kStop;
}
}  // namespace robot_controller_manager
