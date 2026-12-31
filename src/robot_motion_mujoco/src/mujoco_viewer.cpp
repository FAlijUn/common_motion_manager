#include <robot_motion_mujoco/mujoco_viewer.hpp>
#include "viewer_state.hpp"

#include <rclcpp/rclcpp.hpp>
#include <studio/app.h>
#include <studio/io/resources.h>
#include <studio/ux/plugin.h>

#include <stdexcept>
#include <string_view>
#include <utility>

namespace robot_motion_mujoco
{
namespace
{
constexpr char kModelName[] = "robot.mjb";
}  // namespace

MujocoViewer::MujocoViewer(const robot_model_interface::RobotDescription& description)
{
  const robot_mujoco_model::MujocoModel scene(description);
  const auto& model = scene.model();
  model_bytes_.resize(mj_sizeModel(&model));
  mj_saveModel(&model, nullptr, model_bytes_.data(), model_bytes_.size());
}

void MujocoViewer::update(const mjModel& model, mjData& data)
{
  if(!attached_ || !frames_.try_acquire())
  {
    return;
  }
  const auto& frame = *frames_.read_buffer();
  if(!apply_state(model, data, frame))
  {
    if(!invalid_frame_)
    {
      RCLCPP_WARN(rclcpp::get_logger("mujoco_viewer"),
                  "Invalid MuJoCo state. Expected nq=%zu nv=%zu, received %zu/%zu. Check model and state values.",
                  static_cast<std::size_t>(model.nq), static_cast<std::size_t>(model.nv), frame.qpos.size(),
                  frame.qvel.size());
    }
    invalid_frame_ = true;
    return;
  }
  last_frame_ = std::chrono::steady_clock::now();
  time_ = frame.time;
  invalid_frame_ = false;
}

void MujocoViewer::draw_status() const
{
  ImGui::SetWindowSize(ImVec2(222, 96), ImGuiCond_FirstUseEver);
  ImGui::SetWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 240, 92), ImGuiCond_FirstUseEver);
  const char* status = "Live";
  if(!attached_)
  {
    status = "Different model";
  }
  else if(invalid_frame_)
  {
    status = "Invalid state";
  }
  else if(last_frame_ == std::chrono::steady_clock::time_point{})
  {
    status = "Waiting for data";
  }
  else if(std::chrono::steady_clock::now() - last_frame_ > std::chrono::milliseconds(500))
  {
    status = "Stream paused";
  }
  ImGui::TextUnformatted(status);
  ImGui::Text("Simulation time   %.3f s", time_);
}

void MujocoViewer::run()
{
  rclcpp::Node node("mujoco_viewer",
                    rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false));
  auto subscription = node.create_subscription<robot_mujoco_interfaces::msg::MujocoState>(
      "/mujoco/state", rclcpp::QoS(1).best_effort(),
      [this](robot_mujoco_interfaces::msg::MujocoState::ConstSharedPtr frame) {
        frames_.write_buffer() = std::move(frame);
        frames_.publish();
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node.get_node_base_interface());

  mujoco::studio::RegisterProviders();
  mujoco::studio::ModelPlugin model_plugin;
  model_plugin.name = "ROS 2 state";
  model_plugin.data = this;
  model_plugin.post_model_loaded = [](mujoco::studio::ModelPlugin* plugin, const mjModel*, const char* path) {
    static_cast<MujocoViewer*>(plugin->data)->attached_ = path && std::string_view(path) == kModelName;
  };
  model_plugin.do_update = [](mujoco::studio::ModelPlugin* plugin, mjModel* model, mjData* data) {
    static_cast<MujocoViewer*>(plugin->data)->update(*model, *data);
    // In Studio 4.2 true bypasses StepControl::Advance, even when the stream is idle.
    return true;
  };
  mujoco::studio::RegisterPlugin(model_plugin);

  mujoco::studio::GuiPlugin panel;
  panel.name = "ROS 2 | MuJoCo state";
  panel.data = this;
  panel.active = true;
  panel.update = [](mujoco::studio::GuiPlugin* plugin) { static_cast<MujocoViewer*>(plugin->data)->draw_status(); };
  mujoco::studio::RegisterPlugin(panel);

  mujoco::studio::App::Config config;
  config.title = "MuJoCo Studio | ROS 2";
  config.width = 1400;
  config.height = 850;
  config.gfx_mode = mujoco::studio::GraphicsMode::FilamentVulkan;
  config.ini_path = mujoco::studio::GetDefaultIniPath() + ".ros2";
  mujoco::studio::App app(config);
  app.LoadModelFromBuffer(model_bytes_, "application/mjb", kModelName);
  if(!attached_)
  {
    throw std::runtime_error("Studio failed to load the assembled robot model");
  }
  RCLCPP_INFO(node.get_logger(), "MuJoCo Studio %s listening on %s", mj_versionString(), subscription->get_topic_name());

  rclcpp::WallRate rate(60.0);
  while(rclcpp::ok() && app.Update())
  {
    executor.spin_some();
    app.BuildGui();
    app.Render();
    rate.sleep();
  }
}
}  // namespace robot_motion_mujoco
