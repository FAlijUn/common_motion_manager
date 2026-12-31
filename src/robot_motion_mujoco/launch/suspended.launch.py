"""Start the task server with a service-controlled MuJoCo support."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration


def setup_finished(event, context):
    if event.returncode != 0 and not context.is_shutdown:
        return [Shutdown(reason="MuJoCo scene setup failed")]
    return []


def generate_launch_description():
    manager = Path(get_package_prefix("robot_task_manager")) / "lib/robot_task_manager"
    simulator = Path(get_package_prefix("robot_motion_mujoco")) / "lib/robot_motion_mujoco"
    return LaunchDescription([
        DeclareLaunchArgument("height", default_value="0.15", description="Floating base world Z in metres"),
        ExecuteProcess(cmd=[str(manager / "robot_task_manager_node")], output="screen",
                       on_exit=Shutdown(reason="Task server exited")),
        ExecuteProcess(cmd=[str(simulator / "setup_support"), "--height", LaunchConfiguration("height")],
                       output="screen", on_exit=setup_finished),
    ])
