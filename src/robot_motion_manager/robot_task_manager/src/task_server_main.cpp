#include <robot_task_manager/robot_task_manager.hpp>
#include <robot_task_manager/task_action_server.hpp>

#include <rclcpp/rclcpp.hpp>

#include <stdexcept>

int main(int argc, char** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  int result = 0;
  try
  {
    if(args.size() > 2)
    {
      throw std::invalid_argument("Usage: task_action_server [robot_config.yaml]");
    }
    robot_task_manager::RobotTaskManager manager(args.size() == 2 ? args[1] : "");
    if(manager.initialize_control() && manager.start())
    {
      auto server = std::make_shared<robot_task_manager::TaskActionServer>(manager);
      RCLCPP_INFO(server->get_logger(), "Task action server ready on ~/execute_task");
      rclcpp::spin(server);
      manager.shutdown_control();
    }
    else
    {
      result = 1;
    }
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("robot_task_manager"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
