# 机器人业务仿真指南

Common Motion Manager 用于在 MuJoCo 中模拟机器人执行业务任务的过程。业务程序可以在没有真机的情况下发出任务、接收阶段反馈，并根据执行结果决定下一步操作。例如，设备操作界面可以在回位期间显示当前阶段并禁用重复提交，收到成功结果后显示“回位完成”，收到失败结果后显示原因并保留重试入口。

以设备启动后的回位流程为例，业务程序需要知道双腿和腰部是否已经到位、双臂何时开始动作、操作员取消后能否重新提交任务。这里用 **Unitree G1 的 `home` 任务**演示如何验证这些问题。目前任务服务端已注册 `home`，其他业务动作需要另行实现和注册。

[编译与快速开始](../README.md#快速开始) · [仿真场景与窗口](../src/robot_motion_mujoco/README.md) · [任务接口与错误码](../src/robot_motion_manager/robot_task_manager/README.md#调度与取消)

## 一次业务任务如何执行

```mermaid
sequenceDiagram
    participant S as 场景脚本
    participant H as MuJoCo 硬件插件
    participant B as 业务程序
    participant T as 任务服务与行为树
    participant C as 关节控制器
    S->>H: 挂接吊架、设置高度、恢复仿真
    Note over H,C: 硬件上电并完成激活后，控制器和任务服务依次启动
    B->>T: 提交 home 目标
    alt 任务忙碌或任务名未知
        T-->>B: 拒绝目标
    else 目标已接受但参数无效
        T-->>B: ABORTED，错误码 2
    else 目标已接受且参数有效
        loop 每个回位阶段
            T->>C: 发布关节组目标
            C->>H: 写入关节指令
            H-->>C: 返回关节状态
            C-->>T: 更新状态供任务判断是否到位
            T-->>B: 反馈当前阶段和已用时间
        end
        T-->>B: 返回任务终态和执行结果
    end
```

**场景准备**决定机器人从什么状态开始。默认配置下，仿真先停在零时刻。[场景脚本](../src/robot_motion_mujoco/scripts/setup_support)通过服务挂接吊架，将浮动基座的目标高度设为世界坐标 Z = 0.15 m，再恢复物理步进。仿真运行 2 秒后关节上电保持，控制器启动后任务服务才可用。调整初始高度时只需修改启动参数。

**业务任务**决定机器人要完成什么动作。[Home 行为树](../src/robot_motion_manager/robot_meta_task/xml/home/home.xml)先让双腿和腰部回位，双臂保持起始姿态。下半身稳定后，双臂和已装配的灵巧手开始回位，下半身继续保持目标。任务本身不操作吊架。

**业务程序**决定任务结束后做什么。它通过 [ExecuteTask](../src/robot_motion_manager/robot_task_msg/action/ExecuteTask.action) 提交任务并处理结果。实时窗口只用于观察，关闭窗口不会停止任务。无窗口运行时也可以通过 Action 反馈和结果完成验证。

## 运行一次悬空回位

先按[快速开始](../README.md#快速开始)完成编译。每个终端都从工作区根目录执行 `source install/setup.bash`。

**终端 A** 启动任务服务和悬空场景。若要观察启动时的提升过程，可提前在独立终端运行 `ros2 run robot_motion_mujoco mujoco_viewer`。

```bash
ros2 launch robot_motion_mujoco suspended.launch.py height:=0.15
```

**终端 B** 充当业务客户端，提交一次全身回位任务。

```bash
ros2 action send_goal /robot_task_manager/execute_task \
  robot_task_msg/action/ExecuteTask \
  '{task_name: home, parameters: "{}"}' --feedback
```

收到 `Goal accepted` 后，观察 `current_stage` 从 `lower_body` 变为 `upper_body`。阶段名表示进度，业务程序应等到 Action 终态为 `SUCCEEDED` 且 `error_code = 0` 后再执行依赖回位成功的步骤。

当前 [G1 Home 配置](../src/robot_motion_manager/robot_meta_task/config/unitree_g1/home.yaml) 使用 JTC 插值，每阶段插值时间为 3 秒。每个参与判定的关节都需满足位置误差不超过 0.06 rad、速度绝对值不超过 0.08 rad/s，并连续稳定 0.2 秒。两个阶段共用 15 秒超时。业务程序可以记录 `elapsed_time` 比较多次运行，避免用固定延时推断动作完成。

> [!IMPORTANT]
> Home 成功表示指定关节组在支撑条件下完成了回位。当前 G1 尚未接入自主平衡控制器，释放吊架后可能跌倒。仿真结果不能作为真机安全放行依据。

## 验证业务分支

保持终端 A 运行。下列用例使用同一个 Action 入口，可以分别验证业务程序如何处理不同结果。

| 验证场景 | 操作 | 预期结果 | 业务端处理建议 |
| --- | --- | --- | --- |
| 正常完成 | 空闲时提交全身 Home | `SUCCEEDED`，错误码 `0` | 记录耗时，允许进入下一步 |
| 操作员取消 | 收到 `Goal accepted` 后，在发送目标的终端按 Ctrl+C | 正常取消时返回 `CANCELED`，错误码 `1` | 等待终态，再决定是否重新提交 |
| 重复提交 | 第一个 Home 仍在执行时，从另一个终端提交第二个目标 | 第二个目标被拒绝，第一个继续执行 | 保留第一个目标的跟踪记录，避免重复派发 |
| 参数错误 | 空闲时提交下方含未知关节组的请求 | 目标被接受后返回 `ABORTED`，错误码 `2` | 读取 `message`，修正参数后再试 |
| 未注册的任务 | 空闲时将 `task_name` 改为 `unknown_task` | 目标在接收阶段被拒绝 | 核对任务名和注册配置，无需等待执行结果 |

以下请求保留有效的任务名和 JSON 格式，仅将关节组改为不存在的名称，用于验证参数错误分支。

```bash
ros2 action send_goal /robot_task_manager/execute_task \
  robot_task_msg/action/ExecuteTask \
  "{task_name: home, parameters: '{\"groups\":[\"unknown_group\"]}'}" --feedback
```

建议每次验证都记录场景高度、机器人配置、任务参数、最后阶段、耗时、终态和错误码。比较不同参数时，先重启场景以恢复相同的初始姿态，避免上一次回位改变下一次运行的起点。

## 扩展业务场景

| 希望调整的内容 | 修改入口 |
| --- | --- |
| 初始高度、吊架挂接时机等仿真条件 | [场景启动文件](../src/robot_motion_mujoco/launch/suspended.launch.py)与[吊架服务](../src/robot_motion_hardware/README.md#虚拟吊架-virtualsupport) |
| 回位阶段顺序、目标姿态和到位条件 | [Home 行为树](../src/robot_motion_manager/robot_meta_task/xml/home/home.xml)与[任务配置](../src/robot_motion_manager/robot_meta_task/config/unitree_g1/home.yaml) |
| 新增可调用的任务 | 在 [robot_meta_task](../src/robot_motion_manager/robot_meta_task/README.md) 中实现行为树和创建函数，通过 [TaskFactory](../src/robot_motion_manager/robot_meta_task/include/robot_meta_task/task_factory.hpp) 注册，再在[任务管理器初始化](../src/robot_motion_manager/robot_task_manager/src/robot_task_manager.cpp)时加载 |
| 业务系统何时发起任务、失败后是否重试 | 在业务客户端处理目标接收、反馈、取消与结果，参考[任务服务说明](../src/robot_motion_manager/robot_task_manager/README.md) |
