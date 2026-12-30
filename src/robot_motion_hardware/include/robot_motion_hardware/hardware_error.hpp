#pragma once

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

#include <stdexcept>
#include <string>

namespace robot_motion_hardware
{
// Distinguish locally logged validation failures from exceptions raised by the model loader.
class LoggedConfigError final : public std::invalid_argument
{
public:
  using std::invalid_argument::invalid_argument;
};

[[noreturn]] inline void throw_config_error(const std::string& message)
{
  RCLCPP_ERROR(rclcpp::get_logger("robot_motion_hardware"), "%s", message.c_str());
  throw LoggedConfigError(message);
}
}  // namespace robot_motion_hardware
