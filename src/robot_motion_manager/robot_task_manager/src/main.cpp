#include <robot_task_manager/robot_task_manager.hpp>
#include <robot_task_manager/task_action_server.hpp>

#include <rclcpp/rclcpp.hpp>

#include <exception>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    robot_task_manager::RobotTaskManager manager;
    if(manager.initialize_control() && manager.start())
    {
      auto server = std::make_shared<robot_task_manager::TaskActionServer>(manager);
      rclcpp::executors::MultiThreadedExecutor exec;
      exec.add_node(server);
      RCLCPP_INFO(server->get_logger(), "Task action server ready on /robot_task_manager/execute_task");
      exec.spin();
      manager.shutdown_control();
    }
    else if(rclcpp::ok())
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
