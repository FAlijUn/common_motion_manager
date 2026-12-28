#include <robot_motion_backend_factory/robot_motion_backend_factory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <exception>

int main(int argc, char** argv)
{
  const auto logger = rclcpp::get_logger("load_robot_model");
  int status = 0;
  try {
    rclcpp::init(argc, argv);
    const auto config = robot_common::load_robot_config();
    const robot_motion_backend_factory::RobotMotionBackendFactory factory;
    const auto backend = factory.load_backend(config);
    const auto& description = backend->description();
    RCLCPP_INFO(logger, "Loaded robot '%s' from '%s' (motion_backend=%s, end_effector=%s)",
                description.robot_name.c_str(), description.source_path.c_str(), config.motion_backend.c_str(),
                config.end_effector.c_str());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(logger, "%s", error.what());
    status = 1;
  }
  if(rclcpp::ok())
  {
    rclcpp::shutdown();
  }
  return status;
}
