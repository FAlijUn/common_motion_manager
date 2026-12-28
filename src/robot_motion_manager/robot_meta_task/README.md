# G1 Home 回位任务

[home.xml](xml/home/home.xml) 使用 `Sequence`，在骨盆已有支撑时依次执行两个子树。

1. [LowerBodyHome](xml/home/lower_body_home.xml) 让双腿和腰回位。等待期间，上半身保持任务开始时采样的关节位置。
2. [UpperBodyHome](xml/home/upper_body_home.xml) 让双臂和已安装的灵巧手回位。此时持续刷新下半身目标，所有参与回位的组都稳定后才返回成功。

调用方负责提供支撑和安排后续接管。任务不会切换基座类型、操作吊架、下放机器人或控制平衡。当前没有接入 `robot_task_manager`。

## 配置

- 默认从 `robot_config.yaml` 读取 `robot.robot_body`，加载 `config/<robot_body>/home.yaml`。找不到对应文件时会报告完整路径，不会回退到其他机型。
- [robot_groups.yaml](../../robot_config/config/unitree_g1/robot_groups.yaml) 将逻辑组名映射到控制器实例。当前只支持 `type: joint`。左右灵巧手设为可选组，只有整组关节都不存在时才跳过。
- [joint_command_controller_config.yaml](../../robot_config/config/unitree_g1/joint_command_controller_config.yaml) 定义控制器的关节顺序、指令限幅和轨迹模式。轨迹插值由各组的 `JointCommandController` 负责。
- [home.yaml](config/unitree_g1/home.yaml) 的 `home.stages` 定义上下半身分组。可选的 `home.groups` 进一步筛选关节组，筛选后没有关节的阶段会自动跳过。`home.targets` 按组名和关节名定义目标位置、刚度、阻尼和可选前馈力矩。默认全身回位，无手和橡胶手使用 29 个关节，灵巧手使用 43 个关节。目标和增益仅用于仿真，未做实机标定。
- 创建任务时会按装配后的 URDF 和控制器配置校验选中组的关节完整性、限位和增益。未知组、重复组、缺少部分关节或没有可执行的组都会报错。
- 默认要求每个关节的位置误差不超过 0.06 rad、速度绝对值不超过 0.08 rad/s，每个阶段均需连续保持 0.2 s。两个阶段共用 8 s 总时限。计时使用传入的控制周期。

## 只让双臂回位

在 `home.yaml` 中只修改以下字段，其他目标可以保留。

```yaml
home:
  groups: [left_arm, right_arm]
```

此时 Home 只申领左右臂的级联参考接口。`TaskResources` 按逻辑组名保存 `JointMotion`，每个实例只申领一个组的接口，负责发送整组指令、检查位置和速度、清零指令。Home 只等待双臂到位。腰、腿和手仍由原控制者管理。

在 G1 仿真中，仅固定骨盆时腰部仍可在重力下倾倒，双臂可能无法到位。双臂回位测试由另一位控制者保持腰部姿态。如果没有独立的腰部控制，可将 `waist` 加入回位列表。

## 控制循环

先激活硬件和级联控制器，将各组的参考接口导入同一个 `hardware_interface::ResourceManager` 并设为可用。在控制循环外创建任务，可选的第三个参数可指定其他姿态 YAML 文件。

```cpp
#include <robot_meta_task/home.hpp>

auto home = robot_meta_task::make_home_task(hardware, model.urdf_model());
```

如需独立执行其中一个子树，第四个参数可以传入安装目录 `xml/home/` 下的文件名或绝对路径。单独执行时只申领该子树对应的组，调用方负责其他部位的支撑。

```cpp
auto lower = robot_meta_task::make_home_task(hardware, model.urdf_model(), {}, "lower_body_home.xml");
// 单独执行上半身时改用 "upper_body_home.xml"。
```

第三个参数指定的 YAML 只替换回位配置。旧版自定义文件若只提供 `home.groups` 和目标，未定义 `home.stages`，则沿用该机型默认的阶段划分。分组和控制器配置始终按 `robot_config.yaml` 中的 `robot_body` 选择，需与传入的模型一致。

每个控制周期在硬件 `read()` 成功后、各组控制器 `update()` 前执行以下逻辑，最后由调用方执行硬件 `write()`。这里的 `period` 为 `rclcpp::Duration`。

```cpp
const auto status = home->tick(std::chrono::nanoseconds(period.nanoseconds()));
```

- `TaskRunner` 通过 `TaskContext` 将控制周期传给行为树。运行中的 `MoveToHome` 负责写入参考指令、检查关节反馈和判断是否到位。
- `tick()` 和控制器更新在同一线程执行。其他线程可以读取 `status()` 或调用 `cancel()`。取消在下一次运行中的 `tick()` 生效。正在执行的 Home 被取消或超时时，节点会清零指令和增益。调用方应保留外部支撑，并让控制器处理该帧。
- `kSucceeded` 表示已回位。再次调用 `tick()` 只返回最终状态，不会刷新指令。需要保持姿态时，由控制层接管，持续发送目标。没有新指令时，底层控制器按 `command_timeout` 清零，默认超时为 0.1 s。
- 交接时在最后一帧被控制器消费后销毁任务（`home.reset()`），释放参考接口，再由下一位控制者申领。硬件和控制器的生命周期要覆盖整个任务。
- 失败原因可从 `error()` 读取。创建任务时的配置错误和接口申领失败会抛出异常。

## 仿真测试

在 `control-framework-dev:humble-cu132` 容器内执行以下命令。测试通过固定骨盆模拟外部支撑，用 2 ms 步长运行 MuJoCo、硬件插件和级联控制器。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_meta_task --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select robot_config robot_controllers robot_meta_task --return-code-on-test-failure --ctest-args --output-on-failure
colcon test-result --test-result-base build/robot_meta_task --verbose
```
