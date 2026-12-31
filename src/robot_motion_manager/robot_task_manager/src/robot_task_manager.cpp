#include <robot_task_manager/robot_task_manager.hpp>

#include <rclcpp/logging.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp/utilities.hpp>
#include <robot_config/config_load.hpp>
#include <robot_controller_manager/robot_controller_manager.hpp>
#include <home/home.hpp>
#include <robot_meta_task/task_factory.hpp>

#include <exception>
#include <optional>
#include <utility>

namespace robot_task_manager
{
RobotTaskManager::RobotTaskManager(const std::filesystem::path& config_path)
  : config_(config_path.empty() ? robot_config::ConfigLoad::load_robot_config() :
                                  robot_config::ConfigLoad::load_robot_config(config_path))
  , model_(robot_model_interface::RobotModelFactory::create(config_))
{
}

RobotTaskManager::~RobotTaskManager()
{
  shutdown_control();
}

bool RobotTaskManager::initialize_control()
{
  if(controller_manager_ && controller_manager_->running())
  {
    return true;
  }
  // A hardware fault can stop the previous loop before the host requests shutdown.
  shutdown_control();
  const auto logger = rclcpp::get_logger("robot_task_manager");
  if(!rclcpp::ok())
  {
    RCLCPP_ERROR(logger, "Control initialization requires an active ROS context");
    return false;
  }

  try
  {
    auto factory = std::make_unique<robot_meta_task::TaskFactory>();
    robot_meta_task::register_home_task(*factory, model_->urdf_model());
    auto manager = std::make_shared<robot_controller_manager::RobotControllerManager>();
    if(!manager->initialize(config_, *model_) || !manager->start())
    {
      return false;
    }

    auto reader = manager->robot_state();
    auto publisher = manager->motion_targets();
    if(!reader || !publisher)
    {
      RCLCPP_ERROR(logger, "Control loop stopped before task resources could connect");
      return false;
    }
    controller_manager_ = std::move(manager);
    resources_.connect_robot_state(std::move(reader));
    resources_.connect_motion_targets(std::move(publisher));
    resources_.connect_controller_switcher(controller_manager_);
    task_factory_ = std::move(factory);
    return true;
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger, "Failed to initialize task control: %s", error.what());
    shutdown_control();
    return false;
  }
}

void RobotTaskManager::shutdown_control()
{
  stop();
  if(!controller_manager_)
  {
    return;
  }
  task_factory_.reset();
  resources_.connect_controller_switcher(nullptr);
  resources_.connect_motion_targets(nullptr);
  resources_.connect_robot_state(nullptr);
  // RobotControllerManager stops and joins its control thread before unloading the hardware.
  controller_manager_.reset();
}

bool RobotTaskManager::start()
{
  const auto logger = rclcpp::get_logger("robot_task_manager");
  if(running() || !controller_manager_ || !controller_manager_->running() || !rclcpp::ok())
  {
    RCLCPP_ERROR(logger,
                 "Starting the task thread requires active control, an active ROS context and a stopped task thread");
    return false;
  }

  // Reap a previous worker that exited on its own.
  if(task_thread_.joinable())
  {
    task_thread_.join();
  }
  try
  {
    std::lock_guard lock(task_mutex_);
    running_ = true;
    task_thread_ = std::thread(&RobotTaskManager::run, this);
    return true;
  }
  catch(const std::exception& error)
  {
    running_ = false;
    RCLCPP_ERROR(logger, "Failed to start task thread: %s", error.what());
    return false;
  }
}

void RobotTaskManager::stop()
{
  running_ = false;
  if(task_thread_.joinable())
  {
    task_thread_.join();
  }
}

void RobotTaskManager::run()
{
  const auto logger = rclcpp::get_logger("robot_task_manager");
  try
  {
    rclcpp::WallRate rate(config_.task_manager.update_rate);
    std::optional<std::chrono::steady_clock::time_point> previous;
    while(running() && rclcpp::ok())
    {
      if(!controller_manager_->running())
      {
        RCLCPP_ERROR(logger, "Control loop stopped, exiting the task thread");
        break;
      }
      const auto now = std::chrono::steady_clock::now();
      const auto period = previous ? now - *previous : rate.period();
      previous = now;
      update_task(period);
      rate.sleep();
    }
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(logger, "Task thread failed: %s", error.what());
  }
  catch(...)
  {
    RCLCPP_ERROR(logger, "Task thread failed with an unknown exception");
  }
  running_ = false;
  abort_task(robot_task_msg::action::ExecuteTask::Result::CONTROL_STOPPED, "Task or control loop stopped");
}
}  // namespace robot_task_manager
