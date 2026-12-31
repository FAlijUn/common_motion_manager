# RobotControllerManager

`RobotControllerManager` 持有 `hardware_interface::ResourceManager`、控制器插件实例和独立的控制线程。
宿主在 `rclcpp::init()` 后传入同一份机器人配置和已组装的模型。

## 使用方式

```cpp
#include <robot_controller_manager/robot_controller_manager.hpp>
#include <robot_meta_task/task_resources.hpp>
#include <robot_task_manager/robot_task_manager.hpp>

robot_task_manager::RobotTaskManager tasks;
robot_controller_manager::RobotControllerManager manager;
if(!manager.initialize(tasks.config(), tasks.model()) || !manager.start())
{
  return 1;
}
auto publisher = manager.motion_targets();
auto reader = manager.robot_state();
if(!publisher || !reader)
{
  return 1;
}
robot_meta_task::TaskResources resources;
resources.connect_robot_state(reader);
resources.connect_motion_targets(publisher);
auto targets = publisher->layout();
// 将 resources 交给单个任务线程，按需读取反馈并填好 targets 中的组目标。
// 宿主结束任务并等待任务线程退出后停止控制循环。
manager.stop();
```

## 任务侧整机反馈

`manager.robot_state()` 在控制循环运行期间提供本次运行的 [RobotStateReader](../../robot_motion_core/robot_common/include/robot_common/robot_state_reader.hpp)。
宿主在 `start()` 成功后将读取端连接到 `TaskResources`。行为树节点在同一个任务线程中按需读取。

```cpp
// 连接时已分配存储，任务初始化时解析关节索引。
const auto waist = resources.joint_index("waist_yaw_joint");

// 需要反馈时读取。此处以 100 ms 为例。
const auto* state = resources.read_state();
if(state && !state->is_stale(std::chrono::milliseconds(100)))
{
  const double position = state->joints.position[waist];
  const double velocity = state->joints.velocity[waist];
  const double effort = state->joints.effort[waist];
}
```

模型装配完成时统一筛选可驱动关节，硬件描述和 [RobotStateBuffer](src/robot_state_buffer.hpp) 共用
`RobotModelInterface::actuated_joint_names()` 的顺序。管理器在初始化时保存名单副本，避免启停依赖外部模型对象的生命周期。
不同运动后端的内部索引可能不同，按关节名建立映射。
即使控制器激活名单为空，仍然包含全部硬件关节。启动时为三缓冲的每个槽位分配整机状态存储。
每次硬件读取成功后，控制线程按索引写入所有关节，再发布快照。硬件读取失败时跳过发布。

- `sequence` 在每次启动后从 1 开始计数。`stamp` 使用单调时钟，记录控制线程生成快照的时刻。
  驱动可能复用上一帧采样，判断底层传感器是否更新需另看驱动的采样信息。
- 底层 `try_read()` 只获取最新未读帧。`TaskResources::read_state()` 在没有新有效帧时返回上一次有效快照，首次成功前返回 `nullptr`。
- 停机时关闭通道并归还状态接口。任务侧缓存会保留原时间戳。重启后需重新连接读取端，清空旧快照并重新解析索引。

## 任务侧运动目标

只预览模型时直接构造 `RobotTaskManager` 即可。需要控制机器人时，宿主在 `start()` 成功后取出本次运行的发布端，
在任务线程启动前连接到 [TaskResources](../../robot_motion_manager/robot_meta_task/include/robot_meta_task/task_resources.hpp)。
控制循环退出时关闭发布端并归还引用，旧发布端之后一直返回 `false`。
重新启动后需要获取新的发布端并重新连接。连接操作和发布操作应串行执行。

`layout()` 给出可写的控制器实例名和组内关节顺序，数值字段初始为零，不代表机器人当前姿态。
只有配置给透传实例且随启动激活的关节组会出现在模板中。任务仍使用 `waist_controller` 等下游实例名。
`MotionTargetBuffer` 校验目标并交换快照，不持有硬件接口。每个 `PassThroughCommandController`
通过管理器申领所属关节组的全部引用。任一引用冲突时启动失败，已申领的接口随回滚释放。

- 同一任务线程的节点分别调用 `resources.add_motion_target(target)`，每次添加一个组。每组按模板顺序提供全部关节，
  每个关节填写 `position`、`velocity`、`effort`（前馈力矩）、`kp` 和 `kd`。
  可选的组级 `control_mode` 和 `minimum_duration` 与关节指令在同一帧传递。新帧省略模式时使用该组 YAML 默认值。
- 宿主在一次 tick 后调用一次 `resources.publish()`，将所有组作为一帧提交。无论发布成功还是被拒绝，都会清空暂存目标。
  运行中的 Home 取消或失败时，仍需发布节点暂存的清零指令。仅在需要丢弃整帧时调用 `resources.clear_motion_targets()`。
- 未连接、空帧、未知或重复的组、关节缺失或顺序错误、非有限数值和负增益会返回 `false`，不会覆盖待消费的有效帧。
- `true` 表示已发布。三缓冲只保留最新待消费帧，连续两次发布不会合并。需要同步的左右腿目标应放在同一帧。
- 控制线程每周期最多消费一帧。任一所选组等待时间达到其 `command_timeout` 时整帧丢弃。
  未收到新目标的组沿用控制器自身的超时清零逻辑。持续控制时应在超时前重复发布目标。

## 硬件生命周期

| 调用 | 管理器行为 |
|---|---|
| `initialize(config, model)` | [生成硬件描述](../../robot_motion_hardware/src/hardware_description.cpp)，加载硬件和控制器，两者均保持 `UNCONFIGURED` |
| `start()` | 激活硬件，配置所有已装配的控制器并注册级联引用，按初始名单激活控制器，全部成功后启动控制线程 |
| `stop()` | 请求退出循环，等待控制线程按实际激活的逆序停用控制器，再停用仍处于 `ACTIVE` 的硬件 |
| `running()` | 查询控制线程运行标志 |

`MujocoHardware` 在首次配置时重置仿真。停止后再次启动直接激活硬件，保留仿真姿态。
初始化后尚未启动时调用 `stop()` 不改变硬件状态。重新初始化和析构时会关闭并释放硬件。

配置、激活、引用注册、接口分配或线程创建失败时，`start()` 返回 `false`。
启动失败、宿主请求停止、ROS 退出、硬件读写失败和控制循环抛出异常都通过 `stop_components()` 清理。
管理器按 `active_controllers_` 的逆序逐个停用，某个控制器停用失败时继续处理其余控制器和硬件，
不会重新激活已停用的控制器。

若引用仍被占用或控制器拒绝停用，仍处于 `ACTIVE` 的控制器保留借用并阻止重新启动和重新初始化。
归还引用或排除拒绝原因后，再次调用 `stop()` 可重试。若硬件停用失败，管理器记录错误并尝试关闭资源。

宿主串行调用 `initialize()`、`start()` 和 `stop()`，其他线程可通过 `running()` 查询状态。
管理器在默认 ROS 上下文注册关闭前回调。宿主或信号处理线程发起 ROS 关闭时，回调请求停止并等待清理完成，
让控制器在上下文有效期间完成生命周期切换。若启动期间收到关闭请求，管理器会中止启动并清理已激活的组件。
硬件和控制器回调应向管理器返回失败，避免直接在负责清理的线程中调用 `rclcpp::shutdown()`，该线程无法等待自己退出。

## 控制器初始化与配置

`initialize_controllers()` 按 `config.robot_body` 定位 [robot_groups.yaml](../../robot_config/config/unitree_g1/robot_groups.yaml)
和 [joint_command_controller_config.yaml](../../robot_config/config/unitree_g1/joint_command_controller_config.yaml)。
每组的 `plugin` 指定 pluginlib 注册名，`controller` 指定传给 `init()` 的实例名。不同组可以共用插件，实例名必须唯一。

```yaml
groups:
  left_leg:
    controller: left_leg_controller
    plugin: robot_controllers/JointCommandController
    activate_on_start: true

  left_hand:
    controller: left_hand_controller
    plugin: robot_controllers/JointCommandController
    optional: true
    activate_on_start: true
```

`optional` 决定整组关节未装配时能否跳过加载。`activate_on_start` 决定加载成功后是否将实例名加入
`initial_active_controllers_`，两个字段均默认为 `false`。关闭初始激活的控制器仍会加载和配置。

在同一个文件的 `passthrough_controllers` 下配置透传实例。每个下游控制器只能出现一次。
关闭启动激活的组和未装配的可选组会被过滤，透传实例没有可用下游时跳过加载。
未配置透传的关节组不接收任务目标。

```yaml
passthrough_controllers:
  lower_body_passthrough_controller:
    plugin: robot_controllers/PassThroughCommandController
    controllers: [left_leg_controller, right_leg_controller, waist_controller]
```

G1 默认选中全部已装配的组。无末端或装配橡胶手时加载 5 个关节控制器和 2 个透传实例，
装配双灵巧手时加载 7 个关节控制器和 3 个透传实例。
重新初始化时根据当前机型和装配情况重新生成名单。`robot_config.yaml` 无需重复列出控制器名称。
`start()` 每次都按初始名单激活。空名单允许启动硬件读写循环，所有控制器保持 `INACTIVE`。
关节控制器先激活，透传实例后激活。停用和更新都按相反顺序执行。

旧配置中的 `type: joint` 需替换为 `plugin`。管理器根据 pluginlib 中的注册信息选择普通控制器
`ControllerInterface` 或级联控制器 `ChainableControllerInterface` 的加载器。插件名未注册或同时匹配两种基类时，
初始化失败。关节组按实例名从 `joint_command_controller_config.yaml` 读取关节列表，透传实例复用下游关节布局。

管理器按实例名索引 [ControllerInfo](include/robot_controller_manager/controller_info.hpp)，通过
`ControllerInterfaceBase` 持有两类控制器。生命周期状态直接从 `controller->get_state()` 读取。

| 字段 | 记录内容 |
|---|---|
| `name`、`plugin`、`controller` | 实例名、插件注册名和控制器对象 |
| `command_interfaces`、`state_interfaces` | 成功分配的命令和状态接口名，顺序与借用的句柄一致，归还时清空 |
| `reference_interfaces` | 注册成功的级联引用接口名，停机后保留，移除注册时清空。普通控制器始终为空 |
| `target_joints`、`command_timeout` | 任务侧可写的关节顺序和目标超时时间，来自关节控制器配置 |

| G1 末端 | 底层关节控制器 |
|---|---|
| 无末端或橡胶手 | 左右腿、腰部、左右臂，共 5 个 |
| 双灵巧手 | 加上左右手，共 7 个 |

只有可选组的全部关节都未装配时才跳过该组。组内缺少可驱动关节或插件初始化失败时，
管理器释放本次加载的控制器和硬件，`initialize()` 返回 `false`，修正后可重新初始化。

`start()` 在硬件激活后调用 `configure_controllers()`。处于 `UNCONFIGURED` 的控制器执行 `configure()`，
成功后进入 `INACTIVE`。已处于 `INACTIVE` 的控制器会被跳过，重复启停时可复用已有配置。
若任一控制器状态异常或配置失败，管理器停用硬件并返回 `false`，不启动控制线程。
重试时只配置仍处于 `UNCONFIGURED` 的控制器。

## 单控制器接口管理

管理器内部通过 `ControllerInfo& info` 操作指定控制器。宿主仍然调用 `start()` 和 `stop()`。

| 内部调用 | 对指定控制器的操作 |
|---|---|
| `register_reference_interfaces(info)` | 注册级联引用，跳过普通控制器和已注册的控制器 |
| `unregister_reference_interfaces(info)` | 移除引用并退出级联模式。若引用仍被占用，保留注册并返回 `false` |
| `assign_interfaces(info)` | 按声明顺序申领命令和状态接口，已有借用时直接返回成功 |
| `release_interfaces(info)` | 归还命令和状态接口，保留级联引用 |

批量注册或申领失败时，按相反顺序撤销本次调用新增的注册或借用，保留调用前已有的注册或借用。

### 级联引用接口

控制器全部配置成功后，`register_reference_interfaces()` 跳过普通控制器，将支持级联的控制器切换到级联模式，并把导出的引用接口注册到
`ResourceManager`。例如，左腿控制器的输入为 `left_leg_controller/left_knee_joint/position`，
对应的硬件输出为 `left_knee_joint/position`。

只有控制器进入 `ACTIVE` 后，上层才能申领其引用接口。其余控制器的引用已注册且不可申领。
正常 `stop()` 保留注册，再次 `start()` 时复用。
重新初始化和析构时，`unregister_reference_interfaces()` 在控制器销毁前移除引用，避免留下指向控制器存储的句柄。

### 硬件接口分配与释放

激活时，`assign_interfaces(info)` 按指定控制器的声明向 `ResourceManager` 申领命令和状态接口。
`INDIVIDUAL` 保留声明顺序，`ALL` 使用资源管理器返回的全部可用接口，`NONE` 对应空列表。
命令接口独占，状态接口可共享。两个列表都准备好后，管理器才把接口交给该控制器。

若有接口不存在或命令接口已被占用，当前控制器的临时句柄自动归还。
控制器停用成功后，`release_interfaces(info)` 归还所持接口，再次激活时重新申领。

## 单控制器生命周期

管理器内部可单独激活和停用一个已配置的控制器。生命周期状态以 `controller->get_state()` 为准。
管理器在生命周期切换时按实际激活顺序维护 `active_controllers_`。列表保存指向 `controllers_` 中
`ControllerInfo` 的非拥有指针。运行时只有控制线程能在 `read()` 与 `update()` 之间修改列表，
所有控制器退出激活状态后才可清空注册表。

| 内部调用 | 执行顺序 |
|---|---|
| `activate_controller(info)` | 确认处于 `INACTIVE`，级联控制器需已注册引用。申领或复用接口，调用节点的 `activate()`，进入 `ACTIVE` 后开放引用 |
| `deactivate_controller(info)` | 确认处于 `ACTIVE`，检查引用占用并暂停申领，调用节点的 `deactivate()`，进入 `INACTIVE` 后归还借用，保留引用注册 |

已处于目标状态时直接返回成功。上层控制器申领了下层引用时，必须先停用上层。
`ResourceManager` 在同一临界区中检查整组引用并暂停申领，任一引用被占用时整组保持可用。
停用回调执行期间仍持有命令接口，`JointCommandController` 可在归还前清零输出。

激活被拒绝且仍处于 `INACTIVE` 时，只归还本次新增的借用。停用被拒绝且仍处于 `ACTIVE` 时，
保留借用并恢复引用的可用性。生命周期错误导致控制器退出已配置状态时，归还接口并注销引用，
避免下次配置时继续使用旧存储的句柄。

## 批量控制器生命周期

启动与批量操作共用[级联依赖排序](src/controller_dependencies.cpp)。调用方可以按任意顺序传入有显式依赖的实例。
管理器先激活提供引用的下层控制器，先停用使用引用的上层控制器。没有依赖约束时，批量激活沿用输入顺序，批量停用沿用输入逆序。
例如，G1 下半身可以单独作为一批。

```cpp
const std::vector<std::string> lower{ "left_leg_controller", "right_leg_controller", "waist_controller" };
if(!activate_controllers(lower))
{
  return false;
}
// 使用完成后，先停用腰部，再停用右腿和左腿。
return deactivate_controllers(lower);
```

执行前检查完整名单。名称不存在、重复或控制器尚未配置时，整批返回 `false`，不触发生命周期回调。
空列表直接返回成功，已处于目标状态的控制器会被跳过。

遇到失败时停止后续操作，按执行的反序尝试恢复本批已成功切换的控制器。
恢复时使用批次开始前的接口名称和顺序，避免 `ALL` 重新解析时申领其他控制器新开放的引用。
若某个控制器恢复失败，管理器记录名称和实际状态，继续尝试恢复其他控制器。原批次仍返回 `false`。
回滚只恢复生命周期和接口借用，无法撤销控制器回调已清零的输出或重置的轨迹。

批量方法会分配内存并调用生命周期回调。`start()` 在创建控制线程前执行批量激活。
停机时单独处理各控制器，避免触发批量停用失败时的恢复逻辑。

## 运行时切换接口

[controller_switcher.hpp](../../robot_motion_core/robot_common/include/robot_common/controller_switcher.hpp) 定义任务线程使用的切换接口、请求和结果。
`RobotControllerManager` 实现该接口，任务通过 `TaskResources` 调用。
`switch_controllers(request)` 接收同一次切换中需要激活和停用的控制器实例名，立即返回结果快照。
`request_id == 0` 表示提交被拒绝，调用方可读取 `message`，无需继续查询。

受理后返回非零 `request_id` 和 `kPending`。任务线程可在后续 tick 调用 `switch_result(request_id)` 查询。
`kPending` 和 `kRunning` 表示尚未结束，`kSucceeded` 和 `kFailed` 为终态。
同一时刻只允许一个请求待处理或执行。忙时拒绝新请求，不覆盖原计划。
终态可重复查询，直到下一次受理成功。被拒绝的提交不影响前一次结果。
ID 为零、未知或已过期时返回 `std::nullopt`。同一管理器重启后继续分配新的 ID。

提交时，管理器先检查运行状态，再由任务线程调用 `prepare_switch_plan()`，其中先执行 `validate_switch_request()`。
激活和停用名单至少有一项，实例名必须非空、已加载、没有重复且不能同时出现在两个名单中。
仅允许 `ACTIVE` 和 `INACTIVE` 状态。已处于目标状态的条目通过校验。
校验失败时 `message` 返回具体原因。校验不执行生命周期回调，也不申领或释放接口。

直接调用 C++ 接口时，`ControllerSwitchRequest::auto_deactivate` 默认为 `false`，指令接口冲突会导致请求被拒绝。
行为树的 [SwitchControllers](../../robot_motion_manager/robot_meta_task/README.md#在行为树中只指定目标控制器) 省略 `deactivate` 时会开启自动交接。
任务线程汇总待激活控制器通过 `INDIVIDUAL` 声明的指令接口，与运行中控制器实际持有的接口逐一匹配。
只有原控制器的全部指令接口都有人接管时，才会将其加入停用名单。若只覆盖部分接口，拒绝整次切换并报告缺少接管的接口。
显式停用名单优先。共享状态接口和 `ALL` 不触发自动停用。自动生成的计划仍须通过依赖排序与接口冲突检查。

校验通过后，管理器生成内部的 `ControllerSwitchPlan`，其中的指针引用本次运行已加载的 `ControllerInfo`。
`build_switch_order()` 用完整的已注册引用接口名称匹配命令接口。普通硬件接口和共享状态接口不产生级联依赖。
管理器用 Kahn 算法排序，同时满足条件的节点优先选原名单中靠前的节点。

| 计划字段 | 顺序 | 三级级联示例 |
|---|---|---|
| `activate` | 下层提供者先激活 | `motor → arm → planner` |
| `deactivate` | 上层使用者先停用 | `planner → arm → motor` |
| `next_active_controllers` | 保留继续运行的实例，再追加按依赖排序的新实例 | 更新时逆序执行，`planner → arm → motor` |

在上例中，`planner` 需要 `arm/target`，`arm` 需要 `motor/target`。
即使按 `planner, motor, arm` 提交，也会先激活 `motor`。
如果提供者既未在运行也不在激活名单中，或者停用提供者会影响继续运行的使用者，管理器拒绝请求并指出引用接口。
自引用和循环依赖会返回环路中的实例名。未选中的控制器不参与排序。
生成计划不修改实际激活列表。校验失败时清空计划，避免复用上一次的结果。

`validate_switch_interfaces()` 在任务线程中预演接口交接。现有借用以 `ControllerInfo` 记录的实际接口为准，
包括已预分配给未激活控制器的接口。仅本次实际停用的控制器会让出命令接口。
若停用的控制器仍有引用被占用，或者两个实例需要独占同一个命令接口，整份计划被拒绝。
外部借用同样会阻止接管。状态接口允许共享，但必须可用。

计划按拓扑顺序模拟激活，先检查当前实例的接口需求，再开放它的级联引用。
新实例通过 `INDIVIDUAL` 指定需要的引用，`NONE` 不占用接口。
`ALL` 仅在模拟申领时按当时可用的接口展开，不会自动依赖尚未激活的提供者。
需要固定级联关系时请显式声明引用。预检不会预留接口，实际交接时仍需处理申领失败。

任务线程在单个槽位中准备计划，通过原子状态的 release/acquire 操作与控制线程交接所有权。
提交时用 CAS 独占槽位进入 `kPreparing`，校验失败会恢复之前的状态。停机先禁止新请求，
仅在退出清理时等待正在进行的校验结束，避免同时拆卸控制器。控制循环无请求时只读一次原子状态。
有请求时，控制线程只消费一次计划并写回终态。它不取校验锁、不复制或释放计划，也不构造结果消息。
退出循环时仍未处理的请求会以 `kFailed` 结束，重启后不会重放。

### 执行与回滚

`execute_switch_plan()` 和启动批量操作共用单控制器生命周期逻辑。运行时计划保存校验通过的接口名称、
原接口借用名单和原激活顺序。控制线程按以下顺序执行。

1. 从上层到下层停用本次退出的实例。停用回调完成后释放命令和状态接口。
2. 从下层到上层激活新实例。按预检顺序申领接口，激活成功后开放该实例的级联引用。
3. 确认实际激活名单和顺序与计划一致，返回 `kSucceeded`。无需变更的请求也返回成功。
   本周期随后的 `update()` 使用新名单。成功仅表示生命周期和接口交接完成，不代表硬件已执行新指令。

若发生接口冲突或回调拒绝切换，按相反顺序撤销已经完成的操作。恢复原接口和原更新顺序后，
请求返回 `kFailed`，原控制链继续运行。无法恢复或发生未处理异常时，跳过本轮更新和写入并停止控制循环。
回滚无法恢复插件内部已清零的命令和轨迹。切换不会改变下一次启动的默认控制器名单。

原子槽位负责跨线程传递。生命周期回调、接口申领和释放仍可能加锁或分配内存。
500 Hz 的周期预算为 2 ms，使用真机前需测量目标平台上的切换耗时和最坏周期延迟。

## 控制循环

控制线程由 `rclcpp::WallRate` 调度。每轮开始时用 `RCL_STEADY_TIME` 采样一次，同一轮的
`read(time, period)`、`update(time, period)` 和 `write(time, period)` 共用这组时间。
每次启动的首轮使用配置周期，之后使用本轮与上轮开始时刻的实际间隔。系统时间调整和 ROS 仿真时间跳变不会改变该间隔。

1. `read()` 调用 `ResourceManager::read()` 获取硬件反馈，成功后通过 `RobotStateBuffer` 发布整机状态。
2. `process_switch_request()` 取出并执行至多一份切换计划。读取硬件失败时跳过此步骤。
3. `update()` 从三缓冲获取一次本周期快照，再逆序更新已激活的控制器。透传实例读取同一帧，分别写入各自下游的级联引用。
4. 所有更新成功后，`write()` 调用 `ResourceManager::write()` 统一提交命令。激活名单为空时仍执行硬件读写。

级联控制器按下层到上层激活，更新时先执行上层，再由下层读取本周期的引用值并写入关节命令。
调度时直接遍历指针列表，无需按名称查找控制器或重新查询生命周期状态。当前所有激活的控制器共用管理器频率。

若控制器返回错误或抛出异常，管理器通过 `RCLCPP_ERROR` 记录实例名，跳过其余控制器和本轮 `write()`，
退出循环并执行 `stop_components()`。本轮已修改的命令不会提交给硬件。

### 硬件异常处理

当 `HardwareReadWriteStatus::ok` 为 `false` 时，`handle_hardware_error()` 通过 `RCLCPP_ERROR` 记录
读写阶段和失败硬件名称。当前唯一的异常处理动作为 `HardwareErrorAction::kStop`。
读取失败时跳过本轮更新和写入，写入失败时不重试，两种情况均立即退出控制循环。

控制循环直接抛出的 C++ 异常仍由线程入口捕获并停止运行。
当前状态只有 `ok` 和 `failed_hardware_names`，将来按超时、断连等原因选择动作时，还需要驱动和资源管理器提供故障原因。

返回错误的组件可能已由 ros2_control 调用 `on_error()` 并转入 `UNCONFIGURED` 或 `FINALIZED`。
退出时只停用仍处于 `ACTIVE` 的组件，避免把故障组件重新配置为 `INACTIVE`。

## 控制线程配置

宿主通过 [robot_config.yaml](../../robot_config/config/robot_config.yaml) 选择插件和线程配置。
尚未加载控制器时，`MujocoHardware` 在独立线程中以零初始指令推进仿真。
控制线程持续读取反馈并提交当前命令，重力和接触仍会影响机器人姿态。

```yaml
hardware:
  plugin: robot_motion_hardware/MujocoHardware

controller_manager:
  update_rate: 500.0
  thread_priority: 0
```

- `update_rate` 为目标频率，默认 500 Hz，每周期 2 ms。实际周期受操作系统调度和每轮执行耗时影响。
- `thread_priority` 默认 0，使用普通调度 `SCHED_OTHER`。1～99 使用 Linux 实时调度 `SCHED_FIFO`，
  数值越大优先级越高。设置只作用于控制线程。

`start()` 在线程创建成功后返回 `true`，不等待调度结果。控制线程参考
[ros2_control Humble](https://github.com/ros-controls/ros2_control/blob/humble/controller_manager/src/ros2_control_node.cpp#L85-L99)
的处理方式，设置成功时打印 `INFO`，失败时打印 `WARN` 并沿用继承的调度策略继续运行。
普通宿主线程通常使用 `SCHED_OTHER`。需要实时调度时，请通过启动日志确认 `SCHED_FIFO` 已生效。

`stop()` 等待线程退出，可能需要等当前周期休眠结束。析构时自动调用 `stop()`。

## 编译和验证

在 `control-framework-dev:humble-cu132` 容器中运行。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_controller_manager --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_config robot_motion_hardware robot_controller_manager --return-code-on-test-failure --ctest-args --output-on-failure
```
