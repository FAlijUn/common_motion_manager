# 在 RViz2 预览 G1

预览程序通过 `RobotTaskManager` 读取配置，将组装好的 URDF 交给
`robot_state_publisher`。关节保持在零位，超出关节范围时取最近的限位。
预览不会启动硬件、控制器或任务执行器。

## 启动

在仓库根目录进入带图形显示的开发容器。已有容器时可以跳过第一条命令。

```bash
docker compose -f docker/compose.yaml up -d control
docker compose -f docker/compose.yaml exec control bash
```

在容器内构建并启动预览。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_motion_rviz --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch robot_motion_rviz display.launch.py
```

预览直接读取 `robot_config` 包内的默认配置。修改 `robot_config/config/robot_config.yaml`
后，关闭预览，更新配置包并重新启动。

```bash
colcon build --packages-select robot_config
ros2 launch robot_motion_rviz display.launch.py
```

| `robot.end_effector` | 模型 | 可动关节数 |
| --- | --- | ---: |
| 留空或 `none` | 本体，双臂止于手腕 | 29 |
| `unitree_g1` | 双灵巧手 | 43 |
| `unitree_g1_rubber` | 双固定橡胶手 | 29 |

## 检查显示

RViz 预设使用 `world` 作为固定坐标系。在 Displays 面板展开 Robot
可切换 Visual Enabled 和 Collision Enabled。勾选 TF 可显示坐标系。
预览话题位于 `/robot_preview` 下，独立于机器人运行时话题。

`robot.base_type: fixed` 时，预览发布静态的 `world → base_link` 变换。
`floating`（默认）时，预览发布动态变换，初始位姿为原点和单位四元数。
向 `/robot_preview/base_pose` 发送相对于 `world` 的位姿可移动整台机器人。
例如，下面的命令让基座沿 X 轴移动到 0.25 m。

```bash
ros2 topic pub --once /robot_preview/base_pose geometry_msgs/msg/Pose \
  '{position: {x: 0.25}, orientation: {w: 1.0}}'
```

预览保留最近一次有效位姿。当前 MuJoCo 查看器没有向此话题发布仿真状态。

没有桌面时可给启动命令追加 `rviz:=false`，再从另一个已加载 ROS 环境的容器终端检查数据。

```bash
ros2 topic echo --once /robot_preview/joint_states
ros2 topic echo --once --qos-durability transient_local /robot_preview/robot_description
```
