from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    view = PathJoinSubstitution([FindPackageShare("robot_motion_rviz"), "rviz", "model.rviz"])
    # Keep preview joint states and transforms separate from a running robot.
    topics = [("/tf", "/robot_preview/tf"), ("/tf_static", "/robot_preview/tf_static")]
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        Node(package="robot_motion_rviz", executable="model_preview", namespace="robot_preview",
             remappings=topics, output="screen",
             on_exit=Shutdown(reason="Model publisher stopped")),
        Node(package="rviz2", executable="rviz2", namespace="robot_preview",
             arguments=["-d", view], remappings=topics, output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")),
             on_exit=Shutdown(reason="RViz closed")),
    ])
