# G1 Home 回位任务

[home.xml](xml/home/home.xml) 使用 `Sequence`。在骨盆已有支撑时，`PrepareHome` 先检查关节反馈，再根据实际装配、任务的 `groups` 和当前子树选出所需的透传控制器。`SwitchControllers` 一次申请这批控制器，成功后才采样起始姿态并依次执行两个子树。

1. [LowerBodyHome](xml/home/lower_body_home.xml) 让双腿和腰回位。等待期间，上半身保持任务开始时采样的关节位置。
2. [UpperBodyHome](xml/home/upper_body_home.xml) 让双臂和已安装的灵巧手回位。此时持续刷新下半身目标，所有参与回位的组都稳定后才返回成功。

调用方负责提供支撑和安排后续接管。任务不会切换基座类型、操作吊架、下放机器人或控制平衡。可通过 [RobotTaskManager](../robot_task_manager/README.md) 的 `ExecuteTask` Action 调用。

## 通过 TaskFactory 创建任务

宿主在初始化阶段显式注册任务，之后用任务名、JSON 参数字符串和已连接的 `TaskResources` 创建任务。

```cpp
#include <home/home.hpp>
#include <robot_meta_task/task_factory.hpp>

robot_meta_task::TaskFactory factory;
robot_meta_task::register_home_task(factory, model.urdf_model());

auto home = factory.create("home", R"({"groups":["left_arm","right_arm"]})", resources);
```

- `register_home_task()` 读取当前机型的配置，保存已装配且 YAML 允许的组。更换模型或修改回位配置后需重新构建工厂。
- `create()` 通过 `nlohmann::json` 解析参数。空字符串等价于 `{}`，Home 使用注册时的全部可用组。显式指定的 `groups` 必须是非空字符串数组，重复、未知或不可用的组会导致创建失败。
- 每次创建返回独立的 `TaskRunner`，初始状态为 `kReady`。宿主负责调用 `tick()` 并统一发布目标，资源需覆盖任务的整个生命周期。
- 注册新任务时调用 `factory.register_task(name, creator)`。创建函数接收 `const nlohmann::json&` 和 `TaskResources&`，校验任务参数并返回 `std::unique_ptr<TaskRunner>`。参数对象仅在创建期间有效。注册完成后可通过 `has_task(name)` 查询，重复注册会报错并保留原创建函数。

## 配置

- 默认从 `robot_config.yaml` 读取 `robot.robot_body`，加载 `config/<robot_body>/home.yaml`。找不到对应文件时会报告完整路径，不会回退到其他机型。
- [robot_groups.yaml](../../robot_config/config/unitree_g1/robot_groups.yaml) 用 `controller` 将逻辑组名映射到控制器实例，`plugin` 指定管理器加载的插件。左右灵巧手设为可选组，只有整组关节都不存在时才跳过。
- [joint_command_controller_config.yaml](../../robot_config/config/unitree_g1/joint_command_controller_config.yaml) 定义控制器的关节顺序、指令限幅和轨迹模式。轨迹插值由各组的 `JointCommandController` 负责。
- [home.yaml](config/unitree_g1/home.yaml) 的 `home.stages` 定义上下半身分组。可选的 `home.groups` 进一步筛选关节组，筛选后没有关节的阶段会自动跳过。`home.targets` 按组名和关节名定义目标位置、刚度、阻尼和可选前馈力矩。默认全身回位，无手和橡胶手使用 29 个关节，灵巧手使用 43 个关节。目标和增益仅用于仿真，未做实机标定。
- 创建任务时会按装配后的 URDF 和控制器配置校验选中组的关节完整性、限位和增益。未知组、重复组、缺少部分关节或没有可执行的组都会报错。
- `home.control_mode` 仅支持 `ruckig`（默认）和 `jtc`。所有组共用此模式，等待组以任务开始时采集的位置为目标，进入所属阶段后改用回零目标。`home.stages.<stage>.groups` 列出关节组，上下半身的 `minimum_duration` 默认各为 3 秒。Ruckig 将它作为最短时间，受运动约束影响可能更长。JTC 将它作为三次插值的固定时长，必须大于零。旧版列表形式没有时长字段，仅适用于 Ruckig。
- 默认要求每个关节的位置误差不超过 0.06 rad、速度绝对值不超过 0.08 rad/s，每个阶段均需连续保持 0.2 s。两个阶段共用 15 s 总时限。计时使用传入的任务周期。

## 只让双臂回位

在 `home.yaml` 中只修改以下字段，其他目标可以保留。

```yaml
home:
  groups: [left_arm, right_arm]
```

此时 Home 只申请 `upper_body_passthrough_controller`，只向左右臂提交目标。腰、腿和手仍由原控制者管理。如果原控制器还同时负责其他部位，无法完整交接时，切换会失败，Home 不会发送关节目标。

透传实例以 [robot_groups.yaml](../../robot_config/config/unitree_g1/robot_groups.yaml) 的 `passthrough_controllers` 为准。控制权按整个实例切换，回零指令只发给选中的组。例如只选左臂仍会申请双臂共用的透传实例。只选腰也会申请双腿和腰共用的实例。调用方须确保受影响的其他关节有支撑。

在 G1 仿真中，仅让双臂回位时，尚未接管的腰部由 `MujocoHardware` 保持。要让腰部主动回位，可将 `waist` 加入回位列表。

## 独立任务线程按需读取状态

宿主在控制器启动后连接状态读取端，任务初始化时按关节名称解析索引。

```cpp
robot_meta_task::TaskResources resources;
resources.connect_robot_state(controller_manager.robot_state());
const auto waist = resources.joint_index("waist_yaw_joint");

// 行为树节点需要反馈时再读取。100 ms 是示例，超时阈值由任务决定。
const auto* state = resources.read_state();
if(state && !state->is_stale(std::chrono::milliseconds(100)))
{
  const double position = state->joints.position[waist];
  const double velocity = state->joints.velocity[waist];
  const double effort = state->joints.effort[waist];
}
```

- 仅 `read_state()` 会尝试读取新帧。首次有效帧到来前返回 `nullptr`。
- 有新有效帧时更新缓存，否则返回上次有效状态。重复读取不刷新 `sequence` 或 `stamp`。
- `is_stale(timeout)` 比较单调时钟与快照的 `stamp`，间隔达到阈值时返回 `true`。控制循环停止后缓存仍可读，使用前应检查时效。
- 缓存归 `TaskResources` 所有，仅在同一任务线程内使用。下一次成功读取会覆盖数据。重新连接或传入 `nullptr` 会清空缓存，重连后需重新解析索引。

## 在任务中请求控制器切换

`RobotTaskManager::initialize_control()` 将 [ControllerSwitcher](../../robot_motion_core/robot_common/include/robot_common/controller_switcher.hpp)
连接到 `TaskResources`。任务只依赖 `robot_common` 的接口。单独创建资源时，宿主持有切换器的
`shared_ptr` 并调用 `resources.connect_controller_switcher(switcher)`。资源只保存弱引用。

1. 在任务线程调用一次 `resources.switch_controllers(request)`。请求的 `activate` 和 `deactivate` 填写控制器实例名。
2. 若返回的 `request_id` 为 0，提交已被拒绝，读取 `message` 后结束本次尝试。否则保存 ID。
3. 后续 tick 调用 `resources.switch_result(request_id)`。在 `kPending` 或 `kRunning` 时继续等待，
   在 `kSucceeded` 或 `kFailed` 时处理结果。不要在同一个 tick 内循环等待或重复提交。

断开连接后，提交返回失败，查询返回 `std::nullopt`。未知或过期的 ID 也返回 `std::nullopt`。
每次重新初始化控制系统后，应丢弃旧请求 ID。Home 只在开始时申请控制权，任务结束后不会自动切回原控制器。

### 在行为树中只指定目标控制器

Home 的工厂已注册 `SwitchControllers`。其他任务可在创建树之前注册同一个节点。

```cpp
#include <common/switch_controllers.hpp>

robot_meta_task::register_switch_controllers(factory, resources, context);
```

例如，切回 G1 下半身的透传控制时，只需填写要激活的实例名。

```xml
<Timeout msec="1000">
  <SwitchControllers activate="lower_body_passthrough_controller" message="{switch_error}"/>
</Timeout>
```

- 省略 `deactivate` 时，管理器根据指令接口查找当前占用者。新控制器合起来能接管占用者的全部指令时，管理器才自动停用它。只接管腰部时，系统会拒绝自动停用同时负责双腿的下半身透传控制器。无冲突的控制器继续运行。
- 显式填写 `deactivate` 时只停用指定实例。也可以只写 `deactivate`。至少提供一个实例名，多个名字用分号分隔，也可通过 `activate="{controllers}"` 读取黑板中的名单。
- 节点首次 tick 提交一次请求，后续 tick 每次查询一次。切换成功后才执行序列中的下一步。失败时可通过可选的 `message` 输出读取原因。传入 `context` 时，节点名会成为当前任务阶段。
- `Timeout` 的时限由任务自行选择。超时或取消任务只会停止等待，管理器仍可能完成已经受理的切换。

## 独立任务线程的目标发布

同一行为树的节点共享一个 [TaskResources](include/robot_meta_task/task_resources.hpp)。宿主在控制器启动后调用
`resources.connect_motion_targets(controller_manager.motion_targets())`。重启控制器后需要重新连接，连接时会清空旧目标。

```cpp
// 节点在本轮 tick 中各自提交填好的 robot_common::MotionTarget。
resources.add_motion_target(left_leg);
resources.add_motion_target(right_leg);

// 宿主在 tick 结束时统一发布一次。
const bool accepted = resources.publish();
```

每组只添加一次。发布会清空本轮暂存，空帧或无效帧返回 `false`。仅在确实要丢弃整帧时调用
`resources.clear_motion_targets()`，它会一并丢弃其他组的目标和待发的清零指令。

## 在任务中使用 JointMotion

任务持有每个控制组的 [JointMotion](include/robot_meta_task/joint_motion.hpp)，同一任务的多个组可以共享一份
`TaskResources`。先连接反馈和发布端，再用完整的 `JointGroupTarget` 构造各组。下例的 `pose` 来自 `load_home_pose()`。

```cpp
robot_meta_task::TaskResources resources;
resources.connect_robot_state(controller_manager.robot_state());
resources.connect_motion_targets(controller_manager.motion_targets());
const auto& group = pose.groups.at("waist");
robot_meta_task::JointMotion waist(resources, group, std::chrono::milliseconds(100));

// 本轮各组分别填写目标，由宿主统一发布。
waist.command(group.joints);
const bool accepted = resources.publish();
```

- 构造时校验控制器是否可写、关节数量及顺序，按关节名缓存整机状态索引。资源必须比 `JointMotion` 存活更久。任一通道重连后，需重新创建各组实例。
- `capture_positions()` 按需读取反馈，将位置写入传入的目标，速度和前馈力矩清零，保留增益。无有效反馈或反馈过期时抛出异常，目标保持原值。
- `settled()` 比较实际位置、速度和目标值，反馈缺失或过期时返回 `false`。反馈超时默认 100 ms，构造时可单独设置。
- `command()` 只暂存目标。`clear()` 将本组待发目标替换为五个字段全零的指令，保留其他组。需要停用输出时，宿主还需调用 `publish()` 发送这一帧。

## 在任务线程执行 Home

独立运行 Home 时，将关节反馈、运动目标和控制器切换接口连接到同一个 `TaskResources`。下面的 `controller_manager` 是已经启动的管理器的 `shared_ptr`。资源和管理器必须比任务存活更久。控制器管理器重启后，重新连接通道并重建任务。

```cpp
#include <home/home.hpp>

robot_meta_task::TaskResources resources;
resources.connect_robot_state(controller_manager->robot_state());
resources.connect_motion_targets(controller_manager->motion_targets());
resources.connect_controller_switcher(controller_manager);
auto home = robot_meta_task::make_home_task(resources, model.urdf_model());
```

首次调用 `tick()` 前，宿主应等待 `resources.read_state()` 返回有效且未过期的反馈。以下代码在任务线程每周期执行一次，`period` 为实际经过的 `std::chrono::nanoseconds`。

```cpp
const auto status = home->tick(period);
// 同一线程可在此补充其他组的目标。
if(resources.has_motion_targets() && !resources.publish())
{
  throw std::runtime_error("Home target publication failed");
}
```

- `switch_controllers` 阶段只等待切换结果，不提交运动目标。切换失败时从 `home->error()` 读取原因。等待期间取消任务不会发送清零指令，也不会撤销已受理的切换。
- `Home` 通过 `JointMotion` 按需读取反馈、暂存整组目标。下半身完成的同一轮由上半身节点填写全身目标。宿主每轮有目标时发布一次，包含任务结束的那一轮。发布被拒绝时，宿主应检查通道和组配置，不能假设目标已送达。
- 首次执行时没有有效反馈或反馈已过期，任务直接失败，不产生运动目标。反馈时效按单调时钟计算，达到 100 ms 即过期。
- 其他线程可调用 `cancel()` 或读取 `status()`。运行中取消、超时或反馈过期时，节点将参与组的目标替换为全零指令，其他组保持不变。宿主需要发布该帧并保留外部支撑。首次执行前取消不会生成指令。失败原因可从 `error()` 读取。
- `kSucceeded` 表示已回位。终态后再次调用 `tick()` 不会刷新目标。无人接管时，底层控制器按 `command_timeout` 清零，默认超时为 0.1 s。`MujocoHardware` 收到清零的阻抗指令后保持当时实测的关节位置。

第三个参数可指定其他姿态 YAML。若文件没有 `home.stages`，则沿用机型默认的阶段划分。分组和控制器配置按 `robot_config.yaml` 中的 `robot_body` 选择，需与传入的模型一致。

第四个参数可指定安装目录 `xml/home/` 下的子树文件名或绝对路径。内置独立子树只申请本阶段所需的透传实例。自定义 XML 应像 `home.xml` 一样在第一个运动节点前依次放置 `PrepareHome` 和 `SwitchControllers`。

```cpp
auto lower = robot_meta_task::make_home_task(resources, model.urdf_model(), {}, "lower_body_home.xml");
// 单独执行上半身时改用 "upper_body_home.xml"。
```

## 仿真测试

在 `control-framework-dev:humble-cu132` 容器内执行以下命令。`robot_meta_task` 测试行为树分组、阶段切换和异常处理。`robot_controller_manager` 使用固定骨盆的 G1 和 MuJoCo 验证回位、目标接管和控制器超时。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_controller_manager --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_meta_task robot_controller_manager --return-code-on-test-failure --ctest-args --output-on-failure
colcon test-result --verbose
```
