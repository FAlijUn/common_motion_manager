#pragma once

#include <robot_common/triple_buffer.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace robot_motion_hardware
{
// One sensor producer submits complete batches in the configured frame order.
class ImuPublisher
{
public:
  explicit ImuPublisher(const std::vector<std::string>& frames);
  ~ImuPublisher();

  void start();
  void stop();

  // Fill the timestamp and readings in place. The span expires at publish().
  std::span<sensor_msgs::msg::Imu> write_buffer() noexcept { return samples_.write_buffer(); }
  void publish() noexcept;

private:
  void run(std::stop_token token);

  rclcpp::Node node_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr> publishers_;
  robot_common::TripleBuffer<std::vector<sensor_msgs::msg::Imu>> samples_;
  std::atomic<bool> pending_{ false };
  std::jthread thread_;
};
}  // namespace robot_motion_hardware
