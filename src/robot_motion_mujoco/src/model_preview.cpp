#include <robot_motion_mujoco/mujoco_model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_task_manager/robot_task_manager.hpp>

#include <stdexcept>

int main(int argc, char** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const auto logger = rclcpp::get_logger("robot_motion_mujoco");
  int result = 0;
  try
  {
    if(args.size() > 2)
    {
      throw std::invalid_argument("Usage: model_preview [output.mjb]");
    }
    const robot_task_manager::RobotTaskManager manager;
    const auto& robot = manager.model();
    const robot_motion_mujoco::MujocoModel scene(robot.world_description());
    const auto& model = scene.model();
    if(model.nv != static_cast<mjtSize>(robot.total_dof()))
    {
      throw std::runtime_error("MuJoCo DOF count differs from the configured robot");
    }
    if(args.size() == 2)
    {
      scene.save(args[1]);
    }
    const auto& config = manager.config();
    RCLCPP_INFO(logger, "MuJoCo %s: body=%s, end_effector=%s, backend=%s, base=%s, joint_dof=%zu, nv=%zu, "
                        "meshes=%zu, gravity=%.2f, contacts=%zu",
                mj_versionString(), config.robot_body.c_str(), config.end_effector.c_str(),
                config.motion_backend.c_str(), robot_config::to_string(robot.base_type()), robot.joint_dof(),
                static_cast<std::size_t>(model.nv), static_cast<std::size_t>(model.nmesh),
                model.opt.gravity[2], static_cast<std::size_t>(scene.data().ncon));
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger, "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
