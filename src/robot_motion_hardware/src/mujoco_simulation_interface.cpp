#include <robot_mujoco_hardware/mujoco_simulation_interface.hpp>
#include <robot_mujoco_hardware/virtual_support.hpp>

#include <robot_mujoco_interfaces/srv/move_support.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cmath>
#include <exception>

namespace robot_motion_hardware
{
MujocoSimulationInterface::MujocoSimulationInterface()
  : node_("mujoco_simulation_interface", rclcpp::NodeOptions()
                                             .start_parameter_services(false)
                                             .start_parameter_event_publisher(false)
                                             .use_global_arguments(false))
{
  enable_ = node_.create_service<std_srvs::srv::Trigger>(
      "/mujoco/support/enable",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = submit(Operation::kEnable);
        response->message = response->success ? "Support enabled" : "Could not enable support";
      });
  move_ = node_.create_service<robot_mujoco_interfaces::srv::MoveSupport>(
      "/mujoco/support/move", [this](robot_mujoco_interfaces::srv::MoveSupport::Request::SharedPtr request,
                                     robot_mujoco_interfaces::srv::MoveSupport::Response::SharedPtr response) {
        if(!std::isfinite(request->height))
        {
          response->success = false;
          response->message = "Height must be finite";
          return;
        }
        response->success = submit(Operation::kMove, request->height);
        response->message = response->success ? "Target height set" : "Support disabled or simulation stopped";
      });
  release_ = node_.create_service<std_srvs::srv::Trigger>(
      "/mujoco/support/release",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = submit(Operation::kRelease);
        response->message = response->success ? "Support released" : "Simulation stopped";
      });
  resume_ = node_.create_service<std_srvs::srv::Trigger>(
      "/mujoco/resume",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = submit(Operation::kResume);
        response->message = response->success ? "Simulation running" : "Simulation stopped";
      });
  executor_.add_node(node_.get_node_base_interface());
  thread_ = std::jthread([this](std::stop_token token) { run(token); });
}

MujocoSimulationInterface::~MujocoSimulationInterface()
{
  close();
  // The jthread is destroyed first, before the executor and its services.
}

void MujocoSimulationInterface::run(std::stop_token token)
{
  try
  {
    while(!token.stop_requested() && rclcpp::ok())
    {
      executor_.spin_once(std::chrono::milliseconds(20));
    }
  }
  catch(const std::exception& error)
  {
    if(rclcpp::ok())
    {
      RCLCPP_ERROR(node_.get_logger(), "MuJoCo service executor stopped: %s", error.what());
    }
  }
}

bool MujocoSimulationInterface::submit(Operation operation, double height)
{
  height_ = height;
  auto idle = Operation::kIdle;
  if(!pending_.compare_exchange_strong(idle, operation))
  {
    return false;
  }
  pending_.wait(operation);
  return pending_.load() == Operation::kIdle && accepted_;
}

void MujocoSimulationInterface::apply_pending(VirtualSupport& support, bool& paused) noexcept
{
  switch(pending_.load())
  {
    case Operation::kEnable:
      accepted_ = support.enable();
      break;
    case Operation::kMove:
      accepted_ = support.set_target_height(height_);
      break;
    case Operation::kRelease:
      support.release();
      accepted_ = true;
      break;
    case Operation::kResume:
      paused = false;
      accepted_ = true;
      break;
    case Operation::kIdle:
    case Operation::kStopped:
      return;
  }
  pending_.store(Operation::kIdle);
  pending_.notify_one();
}

void MujocoSimulationInterface::close() noexcept
{
  pending_.store(Operation::kStopped);
  pending_.notify_one();
}
}  // namespace robot_motion_hardware
