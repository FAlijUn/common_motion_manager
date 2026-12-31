#include <robot_motion_hardware/imu_publisher.hpp>
#include <robot_motion_hardware/hardware_error.hpp>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>

#include <algorithm>
#include <exception>

namespace robot_motion_hardware
{
namespace
{
std::vector<sensor_msgs::msg::Imu> initial_samples(const std::vector<std::string>& frames)
{
  std::vector<sensor_msgs::msg::Imu> samples(frames.size());
  for(std::size_t i = 0; i < frames.size(); ++i)
  {
    if(frames[i].empty() || std::find(frames.begin(), frames.begin() + i, frames[i]) != frames.begin() + i)
    {
      throw_config_error("Empty or duplicate IMU frame: " + frames[i]);
    }
    samples[i].header.frame_id = frames[i];
  }
  return samples;
}
}  // namespace

ImuPublisher::ImuPublisher(const std::vector<std::string>& frames)
  : node_("imu_publisher", rclcpp::NodeOptions()
                               .start_parameter_services(false)
                               .start_parameter_event_publisher(false)
                               .use_global_arguments(false))
  , samples_(initial_samples(frames))
{
  publishers_.reserve(frames.size());
  for(const auto& frame : frames)
  {
    publishers_.push_back(node_.create_publisher<sensor_msgs::msg::Imu>(
        "/imu/" + frame + "/data", rclcpp::SensorDataQoS().keep_last(1)));
  }
}

ImuPublisher::~ImuPublisher()
{
  stop();
}

void ImuPublisher::start()
{
  if(!thread_.joinable() && !publishers_.empty())
  {
    thread_ = std::jthread([this](std::stop_token token) { run(token); });
  }
}

void ImuPublisher::stop()
{
  if(thread_.joinable())
  {
    thread_.request_stop();
    pending_.store(true);
    pending_.notify_one();
    thread_.join();
    pending_.store(false);
  }
}

void ImuPublisher::publish() noexcept
{
  samples_.publish();
  pending_.store(true);
  pending_.notify_one();
}

void ImuPublisher::run(std::stop_token token)
{
  try
  {
    while(rclcpp::ok())
    {
      // Wake on a new sample or shutdown. A slow subscriber never blocks the sensor driver.
      pending_.wait(false);
      pending_.store(false);
      if(token.stop_requested() || !rclcpp::ok())
      {
        break;
      }
      if(!samples_.try_acquire())
      {
        continue;
      }
      const auto& batch = samples_.read_buffer();
      for(std::size_t i = 0; i < publishers_.size(); ++i)
      {
        if(publishers_[i]->get_subscription_count() > 0)
        {
          publishers_[i]->publish(batch[i]);
        }
      }
    }
  }
  catch(const std::exception& error)
  {
    if(rclcpp::ok())
    {
      RCLCPP_ERROR(node_.get_logger(), "IMU publisher stopped: %s", error.what());
    }
  }
}
}  // namespace robot_motion_hardware
