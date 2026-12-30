# 在 MuJoCo 中加载 G1

`robot_motion_mujoco` 只提供 `model_preview` 和查看器启动脚本。
预览程序通过 `RobotTaskManager` 读取 `robot_config/config/robot_config.yaml`，
使用配置的 MoveIt 或 cuRobo 后端组装本体和末端，再通过
[`robot_mujoco_model`](../robot_motion_core/robot_mujoco_model) 加载组装后的 URDF。
启动查看器时生成临时 MJB 文件，退出时自动清理。

## 编译与运行

开发镜像 `control-framework-dev:humble-cu132` 的 Dockerfile 将 MuJoCo 4.2.0
安装到 `/opt/mujoco`。如果使用已有容器，先确认该目录中有 SDK 和查看器。
在仓库根目录进入运行中的容器。

```bash
docker compose -f docker/compose.yaml exec control bash
```

在容器内执行以下命令。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_motion_mujoco --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch robot_motion_mujoco display.launch.py
```

默认使用 Studio 的 X11 和 Vulkan 渲染。启动脚本仅为 Studio 子进程清除
NVIDIA PRIME 和 GLX 覆盖变量，避免混合显卡环境中出现黑屏。
也可以使用传统的 OpenGL 查看器，或在没有显示器时只验证加载结果。

```bash
ros2 launch robot_motion_mujoco display.launch.py viewer:=simulate
ros2 launch robot_motion_mujoco display.launch.py viewer:=none
```

## 模型与物理设置

- `robot.end_effector` 留空或设为 `none` 加载本体（29 自由度），`unitree_g1`
  加载双灵巧手（43 自由度），`unitree_g1_rubber` 加载双橡胶手（29 自由度）。
  修改 YAML 后执行 `colcon build --packages-select robot_config` 并重新启动预览。
- 在 `robot_config/config/robot_config.yaml` 中用 `robot.base_type` 选择
  `floating`（默认）或 `fixed`。`RobotModelInterface::world_description()` 生成
  连接 `world` 和 `base_link` 的关节，MuJoCo 直接导入该 URDF。原始文件中的
  `base_fixed` 保持 `pelvis` 与 `base_link` 刚性连接。
- 日志中的 `joint_dof` 是机器人关节自由度，`nv` 是总自由度。固定基座时二者相等。
  浮动基座增加 6 个自由度，本体或双橡胶手的 `nv` 为 35，双灵巧手为 49。
- 重力沿 Z 轴为 −9.81 m/s²。地面高度按 G1 Rev 1.0 零位的脚底设置，
  初始时双脚接触地面。日志里的 `contacts` 表示初始接触点数。
- 碰撞几何体参与接触计算，画面只显示机器人的视觉网格。缺少碰撞几何体的
  URDF 链接不会自动生成碰撞形状。
- 当前没有平衡控制器，浮动基座的机器人会在重力作用下倒下。查看初始姿态可先暂停再重置。
