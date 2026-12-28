# MujocoHardware

`robot_motion_hardware/MujocoHardware` 是 ros2_control 的 `hardware_interface::SystemInterface` 插件。
每个实例在宿主进程内持有一套 MuJoCo 模型和仿真数据。插件由 `ResourceManager` 动态加载，
不启动单独的物理线程，也不依赖图形窗口。

## 编译

在 `control-framework-dev:humble-cu132` 容器内执行以下命令。使用与模型预览相同的 MuJoCo SDK。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_motion_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

插件声明位于 `robot_mujoco_hardware/mujoco_hardware.hpp`，由控制循环宿主加载。
`robot_motion_mujoco` 的 Studio 预览使用独立的仿真实例。

## 在控制循环中加载

```cpp
#include <hardware_interface/resource_manager.hpp>
#include <robot_mujoco_hardware/mujoco_description.hpp>
#include <robot_task_manager/robot_task_manager.hpp>

const robot_task_manager::RobotTaskManager manager;
const auto xml = robot_motion_hardware::mujoco_hardware_description(manager.model());
hardware_interface::ResourceManager hardware(xml, true, true);
```

`mujoco_hardware_description()` 在 `world_description()` 的副本中添加硬件声明，
复用已组装的本体、末端和基座，不改写 URDF 文件。插件从 `HardwareInfo::original_xml`
加载同一模型，按名称查找各关节的 `jnt_qposadr` 和 `jnt_dofadr`。
浮动关节、固定关节和从动关节不导出命令。

| 接口 | 含义 |
| --- | --- |
| 状态 `<joint>/position` | 当前关节位置，G1 使用 rad |
| 状态 `<joint>/velocity` | 当前关节速度，G1 使用 rad/s |
| 状态 `<joint>/effort` | 上一步限幅后写入的关节力矩，G1 使用 N·m，不包含接触反力 |
| 命令 `<joint>/position` | 目标位置，rad |
| 命令 `<joint>/velocity` | 目标速度，rad/s |
| 命令 `<joint>/effort` | 前馈力矩，N·m |
| 命令 `<joint>/kp` | 刚度，N·m/rad，非负 |
| 命令 `<joint>/kd` | 阻尼，N·m·s/rad，非负 |

五个命令初始均为零。硬件在 `write()` 内使用 MuJoCo 当前的 `qpos`、`qvel` 计算一次力矩。

```cpp
torque = effort + kp * (position - q) + kd * (velocity - dq);
```

合成力矩受 URDF 的 effort 限制和可选的 `effort` 命令接口 min/max 约束。
纯力矩控制时保持 `kp = kd = 0`。现有调用方使用生成的描述即可继续单独写入 `effort`。
手写的 `<ros2_control>` 需为每个关节声明全部五个命令接口。
[JointCommandController](../robot_controller_manager/robot_controllers/README.md) 统一处理上游指令、超时和渐入。

每周期由宿主依次调用 `read()`、控制器 `update()`、`write()`。重复读取不会推进仿真。
激活后每次成功写入都会将整组力矩按关节限幅后写入 `qfrc_applied`，再执行一次
`mj_step()`。当前模型的固定步长为 2 ms，实时运行时应以 500 Hz 调度。
传入的墙钟周期不会改变物理步长。宿主可在两个周期之间暂停。

命令在两次更新之间保持有效。控制器停止时应通过 `perform_command_mode_switch` 通知硬件
停止对应接口。任一字段停止时，硬件清空该关节的全部五个命令和已施加力矩。
停用硬件会清空所有关节命令并冻结状态，重新激活后从原状态继续。
重新配置会重置仿真。出现非有限值、负增益或力矩计算溢出时整批拒绝并返回错误，宿主应停止控制循环。

## 测试

```bash
colcon build --packages-select robot_motion_mujoco robot_motion_hardware --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_motion_mujoco robot_motion_hardware --return-code-on-test-failure
colcon test-result --test-result-base build/robot_motion_hardware --verbose
```
