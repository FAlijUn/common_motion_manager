#include <robot_motion_mujoco/mujoco_viewer.hpp>
#include <robot_task_manager/robot_task_manager.hpp>
#include <rclcpp/rclcpp.hpp>

#include <exception>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    const robot_task_manager::RobotTaskManager manager;
    robot_motion_mujoco::MujocoViewer viewer(manager.model().world_description());
    viewer.run();
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("mujoco_viewer"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
