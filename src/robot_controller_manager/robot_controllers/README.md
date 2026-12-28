# JointCommandController

`robot_controllers/JointCommandController` 是 ROS 2 Humble 的
`controller_interface::ChainableControllerInterface` 插件。每个实例独占一个关节组的五个命令接口，
由 [MujocoHardware](../../robot_motion_hardware/README.md) 根据实际位置和速度执行 PD 与前馈力矩计算。

## 编译和验证

在 `control-framework-dev:humble-cu132` 容器中运行。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_controllers --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_config robot_motion_hardware robot_controllers --return-code-on-test-failure --ctest-args --output-on-failure
```

[集成测试](test/test_joint_command_controller.cpp) 展示了如何通过 pluginlib 加载控制器、分配硬件接口、
注册级联引用和推进 MuJoCo。测试使用进程内控制循环，无需启动图形窗口。

## G1 分组

[joint_command_controller_config.yaml](../../robot_config/config/unitree_g1/joint_command_controller_config.yaml)
定义了每个控制器的关节顺序、超时、渐入和限幅参数。宿主选择要启动的组，实例名须与 YAML 顶层名称一致。

`on_init()` 调用 `robot_config::ConfigLoad::load_controller_config(get_node()->get_name())`，
按 `robot.robot_body` 从已安装的 `robot_config/config/<robot_body>/` 目录读取 YAML，返回 `robot_config::ControllerConfig`。
实例配置优先于 `defaults`，缺省字段使用结构体默认值。实例不存在或参数无效时初始化失败。
这些字段无需 ROS 参数或 `--params-file`。修改源文件后重新构建 `robot_config` 并重新初始化控制器。

例如，以下配置让腰部控制器使用公共超时时间，单独设置渐入时间。

```yaml
defaults:
  command_timeout: 0.1
  ramp_duration: 0.1

waist_controller:
  joints: [waist_yaw_joint, waist_roll_joint, waist_pitch_joint]
  ramp_duration: 0.2
```

| 分组 | 实例名 | 关节数 |
| --- | --- | --- |
| 下身 | `left_leg_controller`、`right_leg_controller`、`waist_controller` | 6 + 6 + 3 |
| 上身 | `left_arm_controller`、`right_arm_controller` | 7 + 7 |
| 灵巧手 | `left_hand_controller`、`right_hand_controller` | 7 + 7 |

仅 `end_effector: unitree_g1` 使用最后两组。头部和橡胶手为固定连接。

## 选择轨迹生成算法

在各组的 `joints` 同级配置 `control_mode`。所有组默认使用 `direct`，更换模式后需重新初始化。
[控制器](src/joint_controller/joint_command_controller.cpp) 通过
[TrajectoryGenerator](include/robot_controllers/joint_controller/trajectory/trajectory_generator.hpp)
为每个关节组创建独立实例。

| 模式 | 位置与速度的处理 | 需要的状态接口 |
| --- | --- | --- |
| `direct` | 按上层给定的时序下发，适合 WBC、行走策略和已规划的轨迹 | 无 |
| `ruckig` | 使用 [Ruckig](https://github.com/pantor/ruckig) 按各轴速度、加速度和加加速度上限同步规划 | 每关节的 position、velocity |
| `jtc` | 使用 [ROS 2 Humble JTC 默认样条](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html) 中提供位置和速度时的三次 Hermite 插值，按给定时长运行 | 每关节的 position、velocity |

以下片段可合并到已有控制器条目中，保留原有 `joints`。参数仅用于演示，需根据设备限值调整。

```yaml
left_arm_controller:
  control_mode: ruckig
  trajectory:
    max_velocity: [1.5, 1.5, 1.5, 1.5, 1.0, 1.0, 1.0]
    max_acceleration: 3.0
    max_jerk: 12.0

waist_controller:
  control_mode: jtc
  trajectory:
    duration: 0.5
```

- Ruckig 三个上限均必填。每项可用一个正数或与 `joints` 顺序一致的数组，G1 的单位依次为 rad/s、rad/s²、rad/s³。
  规划速度还受组级 `max_velocity` 约束。同步范围限于当前组。
- JTC 使用单段起止位置和速度，`trajectory.duration` 为正数，单位秒。五参数接口没有目标加速度，
  因此只实现三次样条分支，不启动 JTC 节点或 Action。该算法不自动限制加速度和加加速度。
- 两种生成器在首帧和超时恢复时使用实测位置和速度，初始加速度设为零。目标变化时从上一周期轨迹状态重新规划。
  相同位置和速度的完整帧仅刷新超时并更新前馈与增益。到达终点后保持目标值，静止目标请填写零速度。
- `command_timeout` 对所有模式有效。轨迹长于超时时间时，上游需要定期重发完整目标，
  例如在默认 100 ms 超时下每 20 ms 重发。规划失败或采样超出组级位置、速度上限时整组清零并返回错误。

## 输入和执行顺序

每个关节按 `position, velocity, effort, kp, kd` 排列，`effort` 是前馈力矩。
上层已经计算完整力矩时，应将两个增益都置零。宿主需按控制器声明的接口顺序分配命令与状态。

- 控制器仅支持级联模式。配置后导出 `<controller>/<joint>/<field>`，例如
  `left_arm_controller/left_elbow_joint/kp`。宿主必须在激活前调用 `set_chained_mode(true)`，否则激活失败。
  每次发出新指令都需完整写入组内所有字段，包括值未改变的字段。控制器消费后会重置引用，
  没有新帧时继续采样当前轨迹或保持直通目标，直至超时。上游更新频率可以低于底层控制频率。
- 每周期执行 `hardware.read()`、上层控制器更新、各关节组 `update()`、一次 `hardware.write()`。
  传入实际控制周期，当前 MuJoCo 步长为 2 ms。

## 参数与异常

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `joints` | 必填 | 同一组内关节名唯一 |
| `command_timeout` | 0.1 s | 从上次完整帧开始按控制周期累计 |
| `ramp_duration` | 0.1 s | 首帧或超时恢复后，将前馈力矩与两个增益从零线性增至目标值，设为 0 可关闭 |
| `max_position`、`max_velocity`、`max_effort` | 无额外限制 | 组内各字段的绝对值上限 |
| `max_kp`、`max_kd` | 无额外限制 | 组内非负增益的上限 |

不完整帧、非有限数值、负增益会清空整组输出并返回错误。停用或超时也会清零全部五个字段。
超时后可接收新帧重新渐入。超时检测依赖宿主持续调用 `update()`。

**零输出无法维持浮动基座站立。** 站立、平衡和故障接管需要上层实现。
