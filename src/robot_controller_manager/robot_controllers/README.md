# 关节控制器与任务目标透传

## PassThroughCommandController

`robot_controllers/PassThroughCommandController` 是普通的 `controller_interface::ControllerInterface` 插件。
在 [robot_groups.yaml](../../robot_config/config/unitree_g1/robot_groups.yaml) 的 `passthrough_controllers` 中为每个实例配置下游控制器。
管理器在激活前注入同一个只读目标通道，按关节顺序申领下游引用，停用后归还。

```text
Home → TaskResources → MotionTargetBuffer → PassThroughCommandController → JointCommandController → Hardware
```

透传实例仅转发本周期选中的组，传递五个关节字段和组级 `control_mode`、`minimum_duration`。
同一个控制周期内，下游按目标执行轨迹生成和限幅。没有新帧时透传实例不写入引用，避免刷新下游超时计时器。
下身、双臂和可选双手共享一次读帧，实例之间不竞争三缓冲。

## JointCommandController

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

`control_mode` 是默认值。组内设置优先于 `defaults`，上层的 `MotionTarget::control_mode` 只覆盖本次提交的组目标。
下一帧省略模式时恢复配置值。没有新帧时继续执行上一帧，直到触发超时。
控制器始终绑定每个关节的位置和速度反馈，可在激活期间切换模式。

| 模式 | 处理方式 |
| --- | --- |
| `direct` | 按上层给定的时序下发，适合 WBC、行走策略和已规划的轨迹 |
| `ruckig` | 由 [Ruckig](https://github.com/pantor/ruckig) 在速度、加速度和加加速度限制内同步规划 |
| `jtc` | 按指定时长对起终点位置和速度做三次 Hermite 插值，不自动限制加速度和加加速度 |

以下片段可合并到已有控制器条目中，保留原有 `joints`。参数仅用于演示，需根据设备限值调整。

```yaml
left_arm_controller:
  control_mode: ruckig
  trajectory:
    max_velocity: [1.5, 1.5, 1.5, 1.5, 1.0, 1.0, 1.0]
    max_acceleration: 3.0
    max_jerk: 12.0
```

- Ruckig 三个上限均必填。每项可用一个正数或与 `joints` 顺序一致的数组，G1 的单位依次为 rad/s、rad/s²、rad/s³。
  规划速度还受组级 `max_velocity` 约束。同步范围限于当前组。
- 启动时按配置预先创建生成器。未配置三项约束的直通组不能切换到 Ruckig。
- `jtc` 使用项目内置的插值器。控制器默认使用 `jtc` 时须配置正数 `trajectory.duration`。Home 直接指定每段时长，使用默认直通的控制器即可。
- 从直通进入轨迹模式或超时后恢复时，以实测位置、速度和零加速度为起点。在两种轨迹模式间切换、改变目标或时长时，从上一采样状态重新规划。
  重复目标只刷新超时和前馈、增益。切回直通时，指令连续性由上层保证。
- `command_timeout` 对所有模式有效。轨迹长于超时时间时，上游需要定期重发完整目标，
  例如在默认 100 ms 超时下每 20 ms 重发。规划失败或采样超出组级位置、速度上限时整组清零并返回错误。

## 输入和执行顺序

每个关节按 `position, velocity, effort, kp, kd` 排列，`effort` 是前馈力矩。
上层已经计算完整力矩时，应将两个增益都置零。宿主需按控制器声明的接口顺序分配命令与状态。

- 控制器仅支持级联模式。配置后导出 `<controller>/<joint>/<field>`，例如
  `left_arm_controller/left_elbow_joint/kp`。宿主必须在激活前调用 `set_chained_mode(true)`，否则激活失败。
  在关节字段之后还有两个可选组级引用，分别为 `<controller>/control_mode`（0 直通，1 Ruckig，2 JTC）和
  `<controller>/minimum_duration`（秒，Ruckig 的最短时长或 JTC 的固定时长。0 表示 Ruckig 不指定最短时间、JTC 使用配置时长）。二者不占用硬件接口。
  每次发出新指令都需完整写入所有关节字段，包括值未改变的字段。控制器消费后会重置引用，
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
