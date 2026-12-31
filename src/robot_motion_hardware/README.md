# MujocoHardware

`robot_motion_hardware/MujocoHardware` 是 ros2_control 的 `hardware_interface::SystemInterface` 插件。
每个实例在宿主进程内持有一套 MuJoCo 模型和仿真数据。插件由 `ResourceManager` 动态加载，
独立的物理仿真线程无需图形窗口。

## 编译

在 `control-framework-dev:humble-cu132` 容器内执行以下命令。使用与模型预览相同的 MuJoCo SDK。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_motion_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

插件声明位于 `robot_mujoco_hardware/mujoco_hardware.hpp`，由控制循环宿主加载。
插件直接使用 [`robot_mujoco_model`](../robot_motion_core/robot_mujoco_model)。
实时 Viewer 仅显示硬件发布的状态，构建硬件无需构建预览包或任务管理器。

## 虚拟吊架 VirtualSupport

[`VirtualSupport`](include/robot_mujoco_hardware/virtual_support.hpp) 已接入 `MujocoHardware` 的仿真循环。
在 [robot_config.yaml](../robot_config/config/robot_config.yaml) 中配置吊架。G1 的 `pelvis` 和浮动根
`base_link` 刚性相连，吊架对浮动根施加支撑力和姿态力矩。

```yaml
robot:
  base_type: floating
hardware:
  plugin: robot_motion_hardware/MujocoHardware
  write_timeout: 0.1
  power_on_delay: 2.0
  virtual_support:
    enabled: true
    body: pelvis
    initial_lift_height: 0.15
    max_lift_speed: 0.1
    max_force: 900.0
    max_torque: 150.0
```

`initial_lift_height` 是相对复位姿态的提升距离，单位为米，省略时原位支撑。
启动 `robot_task_manager_node` 后，硬件插件在配置阶段自动挂接吊架。吊架从第一个物理步开始工作，关节在 `kPassive` 阶段可以自由摆动。
示例中参考高度用 1.5 秒提升 15 cm，关节在仿真时间达到 2 秒时自动上电。上电延迟和提升同时计时，
激活不会等待吊架到位。吊架持续支撑到手动释放，停用后重新激活不会重复提升。

关闭或省略 `virtual_support.enabled` 即可禁用吊架。固定基座需关闭吊架。
未知连杆和可相对基座运动的连杆会在初始化时被拒绝。

### 仿真运行中操作吊架

启用配置后，`MujocoHardware` 随仿真线程启动以下服务，无需打开 Viewer。停用硬件时服务随之关闭。
服务回调由 [MujocoSimulationInterface](src/mujoco_simulation_interface.cpp) 串行处理，
仿真线程在每帧的首个物理子步前执行请求并确认结果。整个过程独立于关节指令、控制器和 Home 任务。

```bash
# 将浮动根的世界坐标 Z 设为 0.08 m，再升至 0.15 m。可在两次调用之间观察运动。
ros2 service call /mujoco/support/move robot_mujoco_interfaces/srv/MoveSupport '{height: 0.08}'
ros2 service call /mujoco/support/move robot_mujoco_interfaces/srv/MoveSupport '{height: 0.15}'
```

`move` 使用绝对高度，启动时的 `initial_lift_height` 使用相对提升距离。`success: true` 表示仿真线程已设置目标。
实际升降受 `max_lift_speed`、支撑力和接触约束。可在 Viewer 或 `/mujoco/state` 中观察 G1 的 `qpos[2]`。
新目标会覆盖之前的目标。吊架已释放或高度为非有限值时，`move` 返回失败。

**当前 G1 没有自主平衡控制器。释放会立即撤去吊架的力和力矩，机器人可能下落或倾倒。**

```bash
ros2 service call /mujoco/support/release std_srvs/srv/Trigger '{}'
# 重新挂接时以当前位姿为锚点。已挂接时重复调用会保留目标高度。
ros2 service call /mujoco/support/enable std_srvs/srv/Trigger '{}'
```

### 物理组件接口

- `enable()` 记录当前位置与朝向，重复调用保留已有目标。重置仿真前应先调用 `release()`，重置后再启用。
- `set_target_height(z)` 设置世界坐标系中的绝对高度，单位为米。参考高度默认每秒最多变化 0.1 m。
  `height()` 是实测高度，`reference_height()` 是当前参考高度，`target_height()` 是最终目标。
- 每次物理步进前调用一次 `update()`。吊架用位置和姿态 PD 反馈及竖直重力补偿支撑机器人。
  竖直力只能向上，合力和力矩默认分别限制在 900 N 和 150 N·m。实际高度会受负载和接触影响。
- 吊架独占浮动关节的六个 `qfrc_applied` 槽位。平移力使用世界坐标，转动力矩使用基座局部坐标。
  其他关节的驱动力矩与 `xfrc_applied` 保持独立。检测到非法状态时会清除支撑并返回 `false`，调用方应停止步进。
- `release()` 立即清除支撑力和力矩，析构时也会释放。吊架不判断双脚接触或站立稳定性，悬空释放会使机器人下落。

## 通用硬件数据帧

MuJoCo 和 CAN 驱动可以通过 C++17 头文件目标 `robot_motion_hardware::hardware_frames` 共享以下类型。

| 类型 | 帧内容 |
| --- | --- |
| [HardwareState](include/robot_motion_hardware/hardware_state.hpp) | `sensor_msgs::msg::JointState` 保存整组关节反馈 |
| [HardwareCommand](include/robot_motion_hardware/hardware_command.hpp) | 复用 `JointCommand`，包含目标位置、目标速度、前馈力矩、kp 和 kd |

反馈帧的 `joints.position[i]`、`joints.velocity[i]`、`joints.effort[i]` 和指令帧的 `joints[i]` 均对应 `HardwareInfo::joints[i]`。驱动在初始化时建立关节索引与 MuJoCo 地址或 CAN 电机 ID 的映射。
使用 [TripleBuffer](../robot_motion_core/robot_common/README.md) 时，可按实际关节数一次分配每个槽位的存储。

```cpp
#include <robot_common/triple_buffer.hpp>
#include <robot_motion_hardware/hardware_command.hpp>
#include <robot_motion_hardware/hardware_state.hpp>

// 初始化时按 HardwareInfo 顺序设置名称。
std::vector<std::string> names;
for(const auto& joint : info.joints)
{
  names.push_back(joint.name);
}
robot_common::TripleBuffer feedback{ robot_motion_hardware::HardwareState(names) };
robot_common::TripleBuffer commands{ robot_motion_hardware::HardwareCommand(names.size()) };
```

每次发布前，生产者按索引写完整关节反馈帧，保持数组长度和关节名不变。CAN 驱动先在接收线程中收齐本帧数据。
反馈和指令各自维护递增的 `sequence`，初值为零。生产者在槽位外维护计数器，避免轮换槽位时重复编号。
`stamp` 使用主机的 `std::chrono::steady_clock`，分别记录反馈采样或接收时刻、指令生成时刻，供本机判断数据时效。

## IMU 话题

在 [robot_config.yaml](../robot_config/config/robot_config.yaml) 的 `hardware` 下配置 IMU，顺序由列表决定。省略 `imu_frames` 或设为 `[]` 可关闭全部 IMU。

```yaml
hardware:
  plugin: robot_motion_hardware/MujocoHardware
  imu_frames: [imu_in_pelvis, imu_in_torso]
  imu_rate: 200.0  # Hz
```

`MujocoHardware` 初始化时按 URDF 中的同名 link 放置传感器。每个坐标系生成三组原生读数，
分别为 `<frame>_framequat`（相对世界的姿态真值，顺序为 w、x、y、z）、`<frame>_gyro`（局部角速度，rad/s）
和 `<frame>_accelerometer`（局部比力，m/s²）。`model_preview` 和 `mujoco_viewer` 不创建这些传感器。

每个 IMU 对应一个 `sensor_msgs/msg/Imu` 话题，`header.frame_id` 为配置的 link 名。
姿态写入 ROS 四元数的 x、y、z、w 字段。协方差矩阵全零表示协方差未知。
`header.stamp` 是采样时刻的仿真时间，仿真复位时归零。订阅端应使用同一时钟判断数据是否过期。

| 话题 | 坐标系 | 默认采样频率 |
| --- | --- | --- |
| `/imu/imu_in_pelvis/data` | `imu_in_pelvis` | 200 Hz |
| `/imu/imu_in_torso/data` | `imu_in_torso` | 200 Hz |

仿真线程按物理步长累计采样周期。默认吊架场景每 20 个 0.25 ms 子步采样一次。
关闭吊架时物理步长为 2 ms，200 Hz 对应的实际间隔交替为 6 ms 和 4 ms。
采样时调用 `mj_forward` 将读数更新到当前仿真时刻。频率须为正，且不能超过仿真帧率（默认 500 Hz）。

[ImuPublisher](include/robot_motion_hardware/imu_publisher.hpp) 在独立线程中按新样本唤醒，
只向有订阅者的话题发布最新测量值，QoS 为 Best Effort、深度 1。仿真线程启动后即可采样，
无需控制器调用 `read()`。停用硬件时停止发布。IMU 不占用 ros2_control 状态接口，也不进入关节反馈帧。
真机驱动可以链接 `robot_motion_hardware::imu_publisher`，按配置顺序填充 `write_buffer()` 返回的消息和时间戳，
再调用 `publish()` 提交本次样本。每个发布器只允许一个采样线程写入。需要独立时钟的传感器可分别启动发布器。

```bash
ros2 topic echo /imu/imu_in_pelvis/data --qos-reliability best_effort --once
ros2 topic hz /imu/imu_in_torso/data
```

## MuJoCo 状态快照

插件在配置复位和每个仿真周期结束后，将 [MujocoState](../robot_motion_core/robot_mujoco_interfaces/msg/MujocoState.msg)
写入独立的三缓冲。消息与同一次采集的 `HardwareState` 共用 `sequence`。`time` 是仿真秒数，
`qpos`、`qvel` 按 MuJoCo 顺序保存完整状态坐标和速度，包括浮动基座。三个槽位在初始化时按 `nq`、`nv` 分配。

仿真线程启动后，`MujocoStatePublisher` 独占该三缓冲的读取端，使用独立线程以 60 Hz 检查
`/mujoco/state` 的订阅数。只有存在匹配的订阅者且有新帧时才发布最新状态，QoS 为 BestEffort、深度 1。
每次检查后都按周期休眠。无人订阅时，仿真线程仍持续更新快照，发布线程跳过取帧和发送。

停用硬件时，发布线程随仿真线程一起停止。宿主只可在仿真线程停止时调用 `try_acquire_mujoco_state()`，
并在下次取帧或激活前用完返回的指针。仿真运行中或没有新帧时返回 `nullptr`。

```bash
ros2 topic echo /mujoco/state --qos-reliability best_effort --once
ros2 topic hz /mujoco/state
```

## 配置硬件插件

在 [robot_config.yaml](../robot_config/config/robot_config.yaml) 中填写 pluginlib 注册名。
只做模型预览时可以省略整个 `hardware` 节点。

```yaml
hardware:
  plugin: robot_motion_hardware/MujocoHardware
```

硬件描述生成函数自动从模型描述中读取 `source_path`，供插件解析模型资源路径。
组件名取插件名最后的类名，例如 `MujocoHardware`，用于硬件生命周期操作。

## 生成描述并加载

```cpp
#include <hardware_interface/resource_manager.hpp>
#include <robot_motion_hardware/hardware_description.hpp>
#include <robot_task_manager/robot_task_manager.hpp>

const robot_task_manager::RobotTaskManager manager;
const auto xml = robot_motion_hardware::generate_hardware_description(manager.model(), manager.config().hardware);
hardware_interface::ResourceManager hardware(xml, true, true);
```

`generate_hardware_description()` 在 `world_description()` 的副本中添加硬件声明，
复用已组装的本体、末端和基座，不改写 URDF 文件。由 `ResourceManager` 加载配置的插件。
当前生成单个 `system`，插件需支持下表的关节接口。MuJoCo 插件从 `HardwareInfo::original_xml`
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

### 硬件层关节保持

每个驱动关节拥有一个 [JointHold](include/robot_motion_hardware/joint_hold.hpp)，由硬件工作线程独占。
它管理模式和保持位置，不依赖行为树、控制器或 MuJoCo。Home 结束后无需继续运行任务来维持姿态。

在 `robot_config.yaml` 中用 `hardware.power_on_delay` 设置上电前的被动仿真秒数。G1 示例设为 2 秒，省略或设为 0 时立即上电。

- `kPassive` 从配置完成后开始。驱动关节输出零力矩，仿真和状态发布正常运行。激活请求会等待仿真时间达到配置值，再由仿真线程采集当前关节位置并进入 `kHold`。

- `kHold` 会持续施加保持力矩。空指令不会覆盖已记录的位置。仿真时间、重力和接触照常运行，关节保持只作用于驱动关节，浮动根由吊架独立支撑。
- 关节收到正的 `kp`、`kd` 或非零前馈力矩就进入 `kControl`。未接管的关节继续保持。
- 阻抗控制释放时（两个增益和前馈力矩都归零），重新采集实际位置并回到 `kHold`。纯力矩控制接管后，零力矩仍按零力矩执行。
- 硬件仍处于激活状态且 `write()` 停止刷新时，仿真线程在 `hardware.write_timeout` 到期后让
  `kControl` 关节进入 `kHold`。只在进入时记录一次实测位置，后续有效控制指令可以重新接管。
  MuJoCo 默认超时为 0.1 秒，可配置为有限正数，应大于正常写入间隔。

保持模式按位置误差和速度计算期望加速度，采用临界阻尼设计，自然频率为 40 rad/s。用 MuJoCo 质量矩阵和偏置力计算所需力矩。仿真参数未在真机标定。

后续带电机位置闭环的驱动可在独立发送线程中复用 `JointHold`。上电调用 `activate(q)`，
每周期用有效反馈调用 `update(q, command)`，帧过期时传 `nullptr`。进入保持后，
`hold_command(kp, kd)` 生成固定位置、零目标速度和零前馈的五字段指令，驱动负责周期发送。
增益应按关节单独标定。处于其他模式或增益无效时该方法返回 `std::nullopt`。
本仓库尚未接入真机总线。反馈丢失、驱动掉电和通信中断需要设备端保护，关节保持也不能保证整机平衡。

`kControl` 每个物理步使用 MuJoCo 当前的 `qpos`、`qvel` 计算力矩。

```cpp
torque = effort + kp * (position - q) + kd * (velocity - dq);
```

保持和控制模式的力矩都受 URDF 的 effort 限制和可选的 `effort` 命令接口 min/max 约束。
纯力矩控制时保持 `kp = kd = 0`。现有调用方使用生成的描述即可继续单独写入 `effort`。
手写的 `<ros2_control>` 需为每个关节声明全部五个命令接口。
[JointCommandController](../robot_controller_manager/robot_controllers/README.md) 统一处理上游指令、超时和渐入。

## 独立仿真线程

宿主按控制周期串行调用 `read()`、控制器 `update()`、`write()`。仿真线程按模型原始步长用
`rclcpp::WallRate` 调度，G1 默认每 2 ms 交换一次指令与反馈。启用吊架后，每帧执行 8 个 0.25 ms 的物理子步，
每个子步重新计算关节力矩和吊架支撑力，避免浮动基座与关节耦合导致的数值振荡。禁用吊架时每帧只执行一步。
两个线程通过两个单生产者、单消费者三缓冲交换数据。运行期间只有仿真线程访问 `mjData`。

| 操作 | 行为 |
| --- | --- |
| `read()` | 将最新完整反馈复制到地址固定的状态接口。没有新帧时沿用上次反馈 |
| `write()` | 校验并发布整组指令。返回成功表示已提交，紧接着的读取可能仍是上一帧 |
| 仿真周期 | 获取最新指令，计算并限幅力矩，写入 `qfrc_applied`，执行 `mj_step()`，发布反馈 |

未消费的中间帧可能被覆盖。仿真线程用单调时钟检查最近一次 `write()` 提交的时间戳。
控制器的 `command_timeout` 检查上层目标是否更新，硬件的 `write_timeout` 检查控制循环是否持续写入。
持续调用 `write()` 重发相同内容仍算有效写入。
停止某个关节的任一命令接口时，`perform_command_mode_switch()` 立即清空该关节的五个命令并发布更新，
保留其他关节已提交的指令，不刷新原帧的写入时间。力矩变化在仿真线程处理该帧后可见。

宿主应串行执行生命周期切换与读写。配置时重置模型并提供初始反馈。激活会清除旧指令，保留同一份仿真状态，进入保持后才启动控制器。
停用时等待线程退出，保留位置、速度及吊架目标，清零关节命令与驱动力矩。再次激活从保留的状态继续。
关闭、错误处理和析构都会回收线程。

非有限指令或负增益会使 `write()` 拒绝整帧并返回错误。力矩溢出、非有限反馈或仿真不稳定会使
仿真线程记录错误并退出，宿主在后续 `read()` 或 `write()` 收到错误后应停止控制循环。

## 测试

```bash
colcon build --packages-up-to robot_motion_hardware --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_mujoco_model robot_motion_hardware --return-code-on-test-failure
colcon test-result --test-result-base build/robot_motion_hardware --verbose
```
