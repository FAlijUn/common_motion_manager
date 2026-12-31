# robot_motion_mujoco · 业务仿真场景与可视化

本包为 [Common Motion Manager 的业务仿真](../../docs/README.md) 提供场景启动和可视化工具。以 G1 回位为例，场景脚本先准备吊架和初始高度，业务程序再通过 Action 调用 Home。更换仿真初始条件时，Home 的调用方式保持不变。

| 入口 | 用途 |
| --- | --- |
| [suspended.launch.py](launch/suspended.launch.py) | 启动任务服务端，调用场景脚本准备悬空回位环境 |
| [setup_support](scripts/setup_support) | 通过服务挂接吊架、设置目标高度、恢复物理步进 |
| `mujoco_viewer` | 订阅正在运行的仿真状态，观察业务任务的实际执行过程 |
| `model_preview` | 独立检查模型装配结果，不启动任务和控制循环 |

## 模型与渲染

`mujoco_viewer` 和 `model_preview` 共用模型加载流程。
它们通过 `RobotTaskManager` 读取 `robot_config/config/robot_config.yaml`，
使用配置的 MoveIt 或 cuRobo 后端组装本体和末端，再通过
[`robot_mujoco_model`](../robot_motion_core/robot_mujoco_model) 加载组装后的 URDF。
实时窗口直接使用 MuJoCo 4.2.0 的 `mujoco::studio::App`，通过 `LoadModelFromBuffer`
从内存加载 MJB。Studio 使用 Filament 和 Vulkan 渲染，SDL2 负责 X11 窗口。

## 编译与运行

官方 Linux SDK 提供 Studio 头文件和 Filament 库。开发镜像使用
[Studio 构建脚本](../../docker/studio/CMakeLists.txt) 从固定版本的官方源码编译
`/opt/mujoco/lib/libmujoco_studio.so`，并安装 Studio 字体。此步骤需要访问 GitHub。
在仓库根目录执行以下命令，容器需要 X11 显示权限及可用的 Vulkan 驱动。

```bash
docker compose -f docker/compose.yaml build control
docker compose -f docker/compose.yaml up -d control
docker compose -f docker/compose.yaml exec control bash
```

若本机已有 SDK 并且已备好 [Dockerfile](../../docker/Dockerfile) 中的开发依赖，
可在仓库根目录单独构建 Studio 库。安装时需要对 SDK 目录有写权限。

```bash
cmake -S docker/studio -B build/studio -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/mujoco
cmake --build build/studio --target mujoco_studio --parallel 4
cmake --install build/studio
```

在容器内编译 ROS 2 包。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_motion_mujoco --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

## 实时观察 Home

每个终端进入同一容器中的 `/workspace` 并执行 `source install/setup.bash`。G1 默认使用浮动基座和虚拟吊架。
修改配置后先重新编译 `robot_config`，再重启任务节点和 Viewer。

```bash
# 终端 A 先启动窗口，等待硬件状态
ros2 run robot_motion_mujoco mujoco_viewer

# 终端 B 启动唯一的物理仿真，观察吊架提升、关节下垂和自动上电
ros2 launch robot_motion_mujoco suspended.launch.py

# 终端 C 等待任务服务就绪后发送回位任务
ros2 action send_goal /robot_task_manager/execute_task robot_task_msg/action/ExecuteTask \
  '{task_name: home, parameters: "{}"}' --feedback
```

[suspended.launch.py](launch/suspended.launch.py) 同时启动任务节点和 [setup_support](scripts/setup_support)。
后者依次请求挂接[虚拟吊架](../robot_motion_hardware/README.md#虚拟吊架-virtualsupport)、设置目标高度、恢复物理步进。
默认目标为浮动根在世界坐标系下的 Z 高度 0.15 m，可在启动命令后加 `height:=0.10` 修改。
窗口显示机器人实际位姿，不绘制吊索。Home、下降与释放仍由使用者决定执行时机。

单独运行 `ros2 run robot_task_manager robot_task_manager_node` 时，启用了吊架的仿真会暂停等待。
此时在另一个终端运行 `ros2 run robot_motion_mujoco setup_support --height 0.15` 即可继续。
关闭吊架配置时直接启动任务节点，跳过场景脚本。

`hardware.power_on_delay: 2.0` 让关节在重力下自由运动 2 秒，然后自动保持当时的姿态。
设为 `0` 或省略该项可在恢复步进后立即上电。仅启动 Viewer 时显示 `Waiting for data`，窗口不会自行仿真。
上电与 Home 共用同一份硬件仿真状态。想再次观察下垂过程，保留 Viewer 并重新运行悬空场景启动命令。

窗口以 BestEffort、深度 1 订阅 `/mujoco/state`。ROS 回调把最新消息放入三缓冲，
Studio 的 `ModelPlugin::do_update` 在其物理线程读取 `time`、`qpos` 和 `qvel`，
用 `mj_forward()` 更新显示姿态。即使没有新帧，插件也会阻止 Studio 自行步进。
窗口里的暂停、重置和操作控件不会向硬件发送指令。关闭窗口不会停止任务服务。

从 Plugins 菜单可以重新打开 **ROS 2 | MuJoCo state** 面板。
等待首帧时显示初始姿态，收到有效帧后显示 Live 和仿真时间。超过 0.5 秒没有新帧时
显示 Stream paused，收到有效帧后自动恢复。Invalid state 表示帧的维度、数值或四元数异常。
请确保两端的机型、基座和末端配置一致，当前消息无法区分维度相同但关节顺序不同的模型。
实时视图只同步姿态和速度，Studio 的本地计算结果不能用于读取硬件的真实接触力。
MJB 不包含可编辑的 mjSpec，因此 Explorer 显示 No mjSpec loaded 属于正常现象。

如果需要用 Ubuntu 22.04 amd64 的 Mesa 软件 Vulkan 驱动排查显示问题，可以运行以下命令。

```bash
VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.x86_64.json ros2 run robot_motion_mujoco mujoco_viewer
```

## 独立预览

默认启动脚本生成临时 MJB 并使用 SDK 自带的 Studio 程序进行独立预览。它会自行推进仿真，
不会订阅硬件话题。无显示器时可以只检查装配结果。

```bash
ros2 launch robot_motion_mujoco display.launch.py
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
- 独立预览没有硬件吊架和站立控制器，浮动基座的机器人会在重力作用下倒下。查看初始姿态可先暂停再重置。
