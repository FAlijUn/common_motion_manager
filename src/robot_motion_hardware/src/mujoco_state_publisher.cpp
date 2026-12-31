#include <robot_mujoco_hardware/mujoco_state_publisher.hpp>

#include <rclcpp/logging.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/utilities.hpp>

#include <exception>

namespace robot_motion_hardware
{
MujocoStatePublisher::MujocoStatePublisher(robot_common::TripleBuffer<robot_mujoco_interfaces::msg::MujocoState>& frames)
  : frames_(frames)
  , node_("mujoco_state_publisher", rclcpp::NodeOptions()
                                        .start_parameter_services(false)
                                        .start_parameter_event_publisher(false)
                                        .use_global_arguments(false))
{
  publisher_ =
      node_.create_publisher<robot_mujoco_interfaces::msg::MujocoState>("/mujoco/state", rclcpp::QoS(1).best_effort());
}

void MujocoStatePublisher::start()
{
  if(!thread_.joinable())
  {
    thread_ = std::jthread([this](std::stop_token token) { run(token); });
  }
}

void MujocoStatePublisher::stop()
{
  if(thread_.joinable())
  {
    thread_.request_stop();
    thread_.join();
  }
}

void MujocoStatePublisher::run(std::stop_token token)
{
  try
  {
    rclcpp::WallRate rate(60.0);
    while(!token.stop_requested() && rclcpp::ok())
    {
      if(publisher_->get_subscription_count() > 0 && frames_.try_acquire())
      {
        publisher_->publish(frames_.read_buffer());
      }
      rate.sleep();
    }
  }
  catch(const std::exception& error)
  {
    if(rclcpp::ok())
    {
      RCLCPP_ERROR(node_.get_logger(), "MuJoCo state publisher stopped: %s", error.what());
    }
  }
}
}  // namespace robot_motion_hardware
