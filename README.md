<p align="center">
  <img src="docs/cover.svg" width="100%" alt="Common Motion Manager · ROS 2 Humble · Unitree G1 运动控制框架">
</p>

<div align="center">

**在 MuJoCo 中验证机器人业务流程，从下发任务到判断动作是否完成。**

[业务仿真指南](docs/README.md)　·　[快速开始](#快速开始)　·　[运行架构](#运行架构)　·　[模型与控制器](#模型与控制器)　·　[开发指南](#开发指南)

</div>

## Common Motion Manager

Common Motion Manager 是一个面向**机器人业务流程仿真与验证**的运动控制框架。业务程序通过 ROS 2 Action 提交任务、跟踪进度并处理结果。开发者可以在接入真机前，用同一套任务和控制代码反复验证动作顺序、完成条件、取消和异常处理。

当前以 **Unitree G1 悬空回位（Home）** 为示例。MuJoCo 硬件插件自动挂接吊架并提升机器人，行为树负责安排上下半身回位，控制器驱动 MuJoCo 中的关节。框架基于 **ROS 2 Humble 和 C++20**，可在无图形窗口的环境中运行，也可通过 Studio 观察执行过程。

| 想做什么 | 从哪里开始 |
| --- | --- |
| 验证业务程序怎样处理成功、取消和失败 | 按照[业务仿真指南](docs/README.md#验证业务分支)运行 Home 用例，核对 Action 反馈与结果 |
| 改变回位顺序 | 编辑 [Home 行为树](src/robot_motion_manager/robot_meta_task/xml/home/home.xml)，组合上下半身子树 |
| 从 29 个关节切换到 43 个关节 | 在 [机器人配置](src/robot_config/config/robot_config.yaml) 中选择双灵巧手，复用同一份本体 URDF |
| 给不同关节组设置轨迹算法 | 在 [控制器配置](src/robot_config/config/unitree_g1/joint_command_controller_config.yaml) 中设置直通、Ruckig 或 JTC 默认模式，上层可按组逐帧覆盖 |
| 增加一个可调用的任务 | 向 [TaskFactory](src/robot_motion_manager/robot_meta_task/include/robot_meta_task/task_factory.hpp) 注册创建函数，复用同一个 Action 入口 |

## 快速开始

以下示例在 **无图形窗口的 MuJoCo 仿真** 中运行。G1 先让双腿和腰部回位，同时保持双臂的初始姿态。下半身稳定后，双臂开始回位，双腿和腰部继续接收保持目标。

> [!IMPORTANT]
> [G1 默认配置](src/robot_config/config/robot_config.yaml) 使用浮动基座和[虚拟吊架](src/robot_motion_hardware/README.md#虚拟吊架-virtualsupport)。任务节点加载 `MujocoHardware` 后，插件会自动挂接吊架，将浮动基座从复位位置提升 0.15 m。关节自然下垂，仿真运行 2 秒后自动上电保持。Home 全程由吊架支撑。当前没有自主平衡控制器，关闭吊架时请同时将 `robot.base_type` 改为 `fixed` 或另行提供支撑。

### 1. 准备环境

在已配置开发依赖的 Linux 环境中，将仓库作为 colcon 工作区。以下命令从仓库根目录执行。

```bash
git clone https://github.com/FAlijUn/common_motion_manager.git
cd common_motion_manager
```

<details>
<summary><strong>构建依赖与已验证环境</strong></summary>

已在 Ubuntu 22.04、ROS 2 Humble、CUDA 13.2 和 MuJoCo 4.2.0 的开发环境中验证。项目使用 CMake、colcon、C++20 编译器及 ROS 2 开发包，还需要以下依赖。

- [MuJoCo SDK](src/robot_motion_core/robot_mujoco_model/cmake/mujoco_sdk.cmake) 需提供 4.2 兼容的 CMake 包。默认查找 `/opt/mujoco`，也可设置 `MUJOCO_HOME`。
- [cuRobo C++ 运行库](src/robot_motion_core/third_party/curobo_cpp_runtime/CMakeLists.txt) 需要 CUDA Toolkit 12.3 或更高版本及 Warp 原生头文件。默认查找 `/opt/curobo-warp/warp/native/builtin.h`，CUDA 架构默认值为 `120`。其他 GPU 请按实际环境设置 `CUDAARCHS`。模型库同时链接 MoveIt 与 cuRobo，选择 MoveIt 仍需构建 cuRobo 依赖。
- [关节控制器](src/robot_controller_manager/robot_controllers/CMakeLists.txt) 需要 Ruckig。仓库已提供 [BehaviorTree.CPP](src/robot_motion_manager/third_party) 的 x86_64 和 ARM64 预编译库。

如果本机已有开发镜像 `control-framework-dev:humble-cu132`，可在仓库根目录运行以下命令。实时窗口需要 X11、Vulkan 和 [Studio 4.2 C++ 库](docker/studio/CMakeLists.txt)。建议用[配套 Compose 配置](docker/compose.yaml)构建镜像并挂载显示器。

```bash
docker run --rm -it --name cmm-dev --gpus all \
  -v "$PWD:/workspace" -w /workspace control-framework-dev:humble-cu132 bash
```

第二个终端用 `docker exec -it -w /workspace cmm-dev bash` 进入同一个容器。挂载整个仓库，保留 `/workspace/src/` 目录层级。

</details>

### 2. 构建并启动服务端

在终端 A 执行以下命令。构建范围包含任务服务、RViz 和 MuJoCo 预览。

```bash
source /opt/ros/humble/setup.bash
export MAKEFLAGS=-j3
colcon build --packages-up-to robot_task_manager robot_motion_rviz robot_motion_mujoco \
  --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash

# 要观察下垂过程，可先在另一个终端启动 ros2 run robot_motion_mujoco mujoco_viewer
ros2 run robot_task_manager robot_task_manager_node
```

### 3. 发送 Home 目标

在终端 B 进入同一工作区根目录，执行以下命令。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 action send_goal /robot_task_manager/execute_task \
  robot_task_msg/action/ExecuteTask '{task_name: home, parameters: "{}"}' --feedback
```

一次成功运行的关键输出如下。

```text
current_stage: lower_body
current_stage: upper_body

Result:
  error_code: 0
  message: Task completed
  result: upper_body

Goal finished with status: SUCCEEDED
```

**取消任务**时，在终端 B 收到 `Goal accepted` 后按 **Ctrl+C**。任务线程停止行为树并提交所选关节组的清零指令，客户端随后收到 `CANCELED`。在终端 A 按 Ctrl+C 会关闭服务端。

**只让腰和双臂回位**时，将上述命令的目标替换为以下内容。外层是 ROS 2 CLI 接受的 YAML，`parameters` 是 JSON 字符串。

```bash
ros2 action send_goal /robot_task_manager/execute_task \
  robot_task_msg/action/ExecuteTask \
  "{task_name: home, parameters: '{\"groups\":[\"waist\",\"left_arm\",\"right_arm\"]}'}" --feedback
```

同一时间只执行一个任务。忙碌时的新目标和未知任务名会被拒绝。已接收的任务若参数无效或执行失败，会返回 `ABORTED`。完整字段与错误码见 [ExecuteTask.action](src/robot_motion_manager/robot_task_msg/action/ExecuteTask.action)。

## 运行架构

```mermaid
flowchart TB
    A["ROS 2 Action 客户端"] <-->|"目标 · 取消 · 反馈 · 结果"| B["TaskActionServer"]
    B <-->|"单任务槽位"| C["RobotTaskManager · 100 Hz"]
    C --> D["TaskFactory → TaskRunner → Home 行为树"]
    D -->|"运动目标"| E["RobotControllerManager · 500 Hz"]
    E -->|"整机状态"| D
    E -->|"关节指令"| F["MujocoHardware · 独立仿真线程"]
    F -->|"位置 · 速度 · 力矩"| E
```

**为什么任务和控制可以使用不同的频率？** 任务线程每 10 ms 推进一次行为树，控制线程每 2 ms 执行一次 `read → update → write`。两者通过独立的 [三缓冲区](src/robot_motion_core/robot_common/README.md) 交换最新目标和状态。频率均可配置。

同一轮行为树产生的多个关节组目标合并为一帧发布。控制器只在收到新目标时刷新超时计时器。默认连续 **100 ms** 未收到新目标时，控制器会将指令清零。

| 模块 | 关键职责 |
| --- | --- |
| [robot_task_manager](src/robot_motion_manager/robot_task_manager) | 接收 Action、管理单任务槽位、调度任务线程 |
| [robot_meta_task](src/robot_motion_manager/robot_meta_task) | 注册任务、执行行为树、读取反馈和生成关节组目标 |
| [robot_controller_manager](src/robot_controller_manager/robot_controller_manager) | 加载插件、管理控制器生命周期、执行控制循环 |
| [robot_controllers](src/robot_controller_manager/robot_controllers) | 按关节组处理位置、速度、前馈力矩和 PD 增益 |
| [robot_motion_hardware](src/robot_motion_hardware) | 在进程内运行 MuJoCo，读写关节状态和控制指令 |

## 模型与控制器

[RobotModelInterface](src/robot_motion_core/robot_model_interface) 根据 [robot_config.yaml](src/robot_config/config/robot_config.yaml) 选择 `moveit` 或 `curobo` 模型后端，装配 [G1 本体](src/robot_motion_core/robot_description/unitree_g1) 和[末端工具](src/robot_motion_core/robot_tools/model/unitree_g1)。下表只统计可动关节，浮动基座额外增加 6 个速度自由度。

| `robot.end_effector` | 装配结果 | 可动关节 | 控制组 |
| --- | --- | ---: | ---: |
| `none` 或留空 | 双臂止于手腕 | 29 | 5 |
| `unitree_g1_rubber` | 双固定橡胶手 | 29 | 5 |
| `unitree_g1` | 双灵巧手，每手 7 个关节 | 43 | 7 |

服务端和预览程序都读取已安装的 `robot_config.yaml`。修改配置后执行 `colcon build --packages-select robot_config`，再重启相应进程。

```bash
# 无显示器时检查装配结果和 MuJoCo 模型维度
ros2 run robot_motion_mujoco model_preview

# 实时观察任务服务端运行的 Home
ros2 run robot_motion_mujoco mujoco_viewer

# 独立检查装配结果
ros2 launch robot_motion_rviz display.launch.py
ros2 launch robot_motion_mujoco display.launch.py
```

[MuJoCo Studio 4.2 实时窗口](src/robot_motion_mujoco) 订阅 `/mujoco/state`，可在任务执行前后单独打开或关闭。默认的 MuJoCo Studio 预览和 [RViz](src/robot_motion_rviz) 仍用于独立检查模型。

## 开发指南

- **增加任务**　参考 [Home 注册实现](src/robot_motion_manager/robot_meta_task/plugin/src/home/home.cpp)，通过 `register_task(name, creator)` 注册创建函数，在 [RobotTaskManager](src/robot_motion_manager/robot_task_manager/src/robot_task_manager.cpp) 初始化时装入工厂。每次请求创建一个新的 `TaskRunner`。
- **调整目标与到位判定**　编辑 [home.yaml](src/robot_motion_manager/robot_meta_task/config/unitree_g1/home.yaml)。`home.control_mode` 可选 `ruckig` 或 `jtc`。上下半身每阶段默认最短 3 秒，需连续稳定 0.2 秒，共用 15 秒超时。
- **调整控制器**　[robot_groups.yaml](src/robot_config/config/unitree_g1/robot_groups.yaml) 管理控制器实例、插件和启动选择。[关节控制器配置](src/robot_config/config/unitree_g1/joint_command_controller_config.yaml) 设置默认模式和 Ruckig 运动约束。

在工作区根目录运行任务与 Action 集成测试。

```bash
colcon test --packages-select robot_meta_task robot_task_manager \
  --return-code-on-test-failure --ctest-args --output-on-failure
colcon test-result --verbose
```

---

封面由仓库中的 G1 URDF、视觉网格及 Home 关节目标生成。模型来源及授权见 [G1 说明](src/robot_motion_core/robot_description/unitree_g1/README.md) 和 [模型许可证](src/robot_motion_core/robot_description/unitree_g1/LICENSE)。各软件包与第三方组件的许可见对应目录。
