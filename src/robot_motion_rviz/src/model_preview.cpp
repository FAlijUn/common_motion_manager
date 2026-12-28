#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_state_publisher/robot_state_publisher.hpp>
#include <robot_task_manager/robot_task_manager.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>

namespace
{
sensor_msgs::msg::JointState preview_pose(const urdf::Model& model)
{
  sensor_msgs::msg::JointState state;
  for(const auto& [name, joint] : model.joints_)
  {
    if(joint->type == urdf::Joint::FIXED || joint->mimic)
    {
      continue;
    }
    double position = 0.0;
    if(joint->limits && joint->type != urdf::Joint::CONTINUOUS)
    {
      position = std::clamp(position, joint->limits->lower, joint->limits->upper);
    }
    state.name.push_back(name);
    state.position.push_back(position);
  }
  return state;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    const robot_task_manager::RobotTaskManager manager;
    const auto& model = manager.model();
    rclcpp::NodeOptions options;
    options.start_parameter_services(false);
    options.start_parameter_event_publisher(false);
    // Keep all fixed transforms in one retained TF message for late subscribers.
    const auto xml = model.is_floating_base() ? model.description().urdf_xml : model.world_description().urdf_xml;
    options.parameter_overrides({rclcpp::Parameter("robot_description", xml)});
    auto node = std::make_shared<robot_state_publisher::RobotStatePublisher>(options);
    geometry_msgs::msg::TransformStamped base;
    std::unique_ptr<tf2_ros::TransformBroadcaster> floating_tf;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr base_pose;
    if(model.is_floating_base())
    {
      base.header.frame_id = model.world_frame;
      base.child_frame_id = model.base_link();
      base.transform.rotation.w = 1.0;
      floating_tf = std::make_unique<tf2_ros::TransformBroadcaster>(node);
      base_pose = node->create_subscription<geometry_msgs::msg::Pose>(
          "base_pose", 1, [&](const geometry_msgs::msg::Pose& pose) {
            const auto& p = pose.position;
            const auto& q = pose.orientation;
            const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
               !std::isfinite(norm_squared) || std::abs(norm_squared - 1.0) > 1e-5)
            {
              RCLCPP_WARN(node->get_logger(), "Ignoring invalid base pose");
              return;
            }
            base.transform.translation.x = p.x;
            base.transform.translation.y = p.y;
            base.transform.translation.z = p.z;
            base.transform.rotation = q;
          });
    }
    auto state = preview_pose(model.urdf_model());
    auto publisher = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
    auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&] {
      state.header.stamp = node->now();
      if(floating_tf)
      {
        base.header.stamp = state.header.stamp;
        floating_tf->sendTransform(base);
      }
      publisher->publish(state);
    });
    RCLCPP_INFO(node->get_logger(), "Preview: body=%s, end_effector=%s, backend=%s, base=%s, "
                                    "joint_dof=%zu, total_dof=%zu",
                manager.config().robot_body.c_str(), manager.config().end_effector.c_str(),
                manager.config().motion_backend.c_str(), robot_config::to_string(model.base_type()),
                model.joint_dof(), model.total_dof());
    rclcpp::spin(node);
  }
  catch(const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("model_preview"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
