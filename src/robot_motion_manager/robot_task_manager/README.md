# RobotTaskManager 单任务服务

`robot_task_manager_node` 提供 [ExecuteTask](../robot_task_msg/action/ExecuteTask.action) 接口，默认地址为 `/robot_task_manager/execute_task`。当前注册了 `home`。构造 `RobotTaskManager` 只加载配置和模型，模型预览不会启动硬件、控制循环或 Action Server。

## 在 G1 仿真中运行

下面的命令假设仓库根目录挂载到容器内的 `/workspace`。服务端直接读取已安装的 [robot_config.yaml](../../robot_config/config/robot_config.yaml)。G1 默认使用浮动基座和虚拟吊架，启动时自动提升 15 cm，并在上电后接受任务。使用固定基座时请关闭 `hardware.virtual_support.enabled`。Home 需要外部支撑，不负责平衡控制、操作吊架或持续保持姿态。

在第一个终端编译并启动服务端。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to robot_task_manager --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
ros2 run robot_task_manager robot_task_manager_node
```

在第二个终端提交任务。

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 action send_goal /robot_task_manager/execute_task robot_task_msg/action/ExecuteTask \
  '{task_name: home, parameters: "{}"}' --feedback
```

看到 `Goal accepted` 后，在**发送目标的终端**按 Ctrl+C 可请求取消当前目标。等待 `CANCELED` 结果后再发送新目标。在服务端终端按 Ctrl+C 会关闭整个进程。

`parameters` 为 JSON 对象字符串，空字符串和 `{}` 都会使用配置中的全部可用组。例如 `{"groups":["waist","left_arm","right_arm"]}` 只让腰部和双臂回位。选择部分关节组时，调用方需保证其他部位有支撑。

## 任务资源

`initialize_control()` 启动控制循环后，将整机反馈、运动目标发布和控制器切换连接到同一个
[`TaskResources`](../robot_meta_task/README.md#在任务中请求控制器切换)。任务在进程内提交切换请求，
在后续 tick 查询结果。Home 根据实际参与的组自动申请 `robot_groups.yaml` 中的透传控制器，成功后才开始回位。
切换失败时 Action 返回 `EXECUTION_FAILED` 并附上原因。任务结束后保留当前控制器。
`shutdown_control()` 先等待任务线程退出，再断开资源并销毁控制器管理器。

## 调度与取消

1. Action 回调在互斥锁保护下预留唯一槽位。任务线程未启动、任务名未知或已有任务占用槽位时，直接拒绝请求，不排队、不抢占。
2. ROS 确认接收后，任务线程通过 `TaskFactory` 创建行为树。默认以 100 Hz 调用 `tick()`，每个周期最多发布一帧运动目标。参数错误以 `ABORTED` 返回，具体原因见 `message`。
3. Action 的反馈定时器每 50 ms 取一次最新进度。`current_stage` 表示当前阶段，`elapsed_time` 以秒计。代码在锁外执行行为树、发布目标、发送反馈和结果。
4. 取消只针对当前目标。在 `switch_controllers` 阶段取消时，Home 停止等待，不撤销已提交的切换，也不发送关节指令。运动阶段取消时，Home 提交所选组的清零指令。清零帧发布失败会返回失败。发布成功只表示控制通道已接收指令。
5. 任务结束后销毁行为树，服务端取走结果并释放槽位。终态后不再刷新目标。没有新指令时，控制器会按 `command_timeout` 清零。`MujocoHardware` 收到清零的阻抗指令后重新保持当前关节位置。

`result` 保存任务最后进入的阶段，未进入任何阶段时为空。`error_code` 的取值见下表。

| 值 | 常量 | 含义 |
| --- | --- | --- |
| 0 | OK | 任务成功 |
| 1 | CANCELED | 已完成取消处理 |
| 2 | INVALID_PARAMETERS | 参数或分组无效 |
| 3 | EXECUTION_FAILED | 行为树执行失败 |
| 4 | CONTROL_STOPPED | 任务线程或控制循环已停止 |
| 5 | PUBLISH_FAILED | 运动目标发布失败 |

## 测试

```bash
colcon test --packages-select robot_meta_task robot_task_manager --return-code-on-test-failure --ctest-args --output-on-failure
```
