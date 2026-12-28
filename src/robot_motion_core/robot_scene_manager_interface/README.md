# robot_scene_manager_interface

本包提供 MoveIt 和 cuRobo 两个进程内 C++ 后端。工厂按 `robot.yaml` 的 `motion_backend` 选择后端，第一次调用 `scene_manager()` 时构造场景。cuRobo 从已装配的 URDF 和可选 SRDF 在内存中构建场景专用的全 link FK 模型，用于跟踪碰撞几何和抓取帧。

## 使用共同接口

以下代码在持有已加载的 `backend` 时调用。位姿均相对于场景坐标系，长度单位为米。点云、ROS 订阅和服务不参与这条路径。

```cpp
namespace scene_api = robot_scene_manager_interface;
auto& scene = backend->scene_manager();
Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
pose.translation() = Eigen::Vector3d(0.4, 0.2, 0.8);
scene.add_object({"workpiece", scene_api::Box{{0.08, 0.05, 0.04}}, pose});

// 先使用 set_joint_positions 更新到抓取时刻的关节位置。
scene.attach_object("workpiece", "Link_L_Gripper",
                    {"Link_L_Gripper_Left_Finger", "Link_L_Gripper_Right_Finger"});
bool colliding = scene.in_collision();
auto world_T_workpiece = scene.object_pose("workpiece");

// 更新到释放时刻，再把工件按当前世界位姿放回环境。
scene.detach_object("workpiece");
scene.remove_object("workpiece");
```

`set_joint_positions` 按名称更新独立关节，未提供的关节保持原值。`move_object` 设置世界物体的绝对位姿。挂载期间仅允许通过机器人运动移动工件，释放后可再次移动或删除。宿主 link 和显式 touch links 允许与被抓工件接触。`set_collision_allowed(first, second, allowed)` 设置一对名称的允许碰撞规则。调用方负责同一场景的并发同步。

## 候选关节指令的碰撞保护

业务在控制会话开始时构造一次 `CollisionGuard`，再用同一个 guard 检查每帧 IK 输出。默认策略为 `StopPolicy`。场景和后端需要在整个会话内保持有效。

```cpp
#include <robot_collision_interface/collision_guard.hpp>

using robot_collision_interface::CollisionGuard;
CollisionGuard guard(backend->collision_checker());

// measured 和 candidate 的类型均为 robot_collision_interface::JointPositions。
// 多线程程序在本次 evaluate 期间持有与场景更新方共用的锁。
const auto decision = guard.evaluate(measured, candidate);
if (decision.allowed) {
  // 将 candidate 提交给执行层。
} else {
  // 执行层根据 report.status 处理拒绝，并决定是否取消在途轨迹。
}
```

检查按关节名称从实测位置线性插值到候选位置，包含两端。每个指令关节都需要实测值，只有实测值的关节保持该值，两份输入都省略的关节使用场景当前值。输入使用单自由度关节，连续转动关节的角度需按执行器实际走向展开。试算保留场景中的挂载和允许碰撞规则，场景实测位姿保持原值。

默认最大关节步长为 0.02（转动关节 rad，移动关节 m），每次最多 32 个采样点，可通过 `backend->collision_checker({max_joint_step, max_samples})` 设置。遇到首个碰撞样本即拒绝，`report.collision_fraction` 给出该样本所在的路径比例。非法输入、超出采样预算或后端查询失败也会拒绝。放行仅表示本次离散采样全部通过。控制器的插值路径、制动及在途指令由执行层管理。

## 几何与碰撞语义

共同接口支持球、长方体和圆柱世界物体。MoveIt 调用 PlanningScene / FCL。cuRobo 使用本地 C++ runtime 的 CUDA Scene 保存世界物体，按需从它的 GPU 缓冲区查询球与启用几何体的重叠。删除物体会回收几何槽位，其他物体的句柄继续有效。cuRobo 的 `native_scene()` 提供只读访问。

cuRobo 处理 URDF 的 `collision` 几何；`visual` 单独存在时不参加碰撞检查。球使用原半径，圆柱按轴向分片后以球覆盖，夹爪安装板和指垫等箱体保留方向与三条边长，URDF mesh 使用外包球。机器人自碰撞和手持物与机器人之间的碰撞先用球对筛选。球体与圆柱再按球心到有限圆柱实体的距离判定，包含侧面、端面和端面边缘。圆柱对圆柱使用原始半径、高度和当前位姿。平行轴检查轴向区间与径向距离，其他方向通过 libccd 的 GJK 检查两个有限圆柱是否相交。箱体与环境按原始形状求交，其余机器人几何与环境通过 GPU 球查询检查。保守外包可能比 MoveIt 的几何体更早报告碰撞。cuRobo 的挂载与成对过滤作用于这个场景管理器的查询；独立创建的 cuRobo 规划器有自己的机器人碰撞模型。

本接口返回布尔碰撞结果。MoveIt 的接触明细和场景差分可通过其原生 `native_scene()` 使用。cuRobo 世界 mesh 和体素距离场未接入本包的单状态查询。

## 迁移范围

| 源码目录 | 提供的能力 |
| --- | --- |
| `third_party/moveit_core` | 现有包名为 `moveit_robot_model`。包含 PlanningScene、碰撞世界、允许碰撞矩阵、FCL 和所需依赖。 |
| `third_party/moveit_planning` | PlanningSceneMonitor、CurrentStateMonitor 及其加载器。 |
| `third_party/moveit_occupancy_map_monitor` | OccupancyMapMonitor、占据地图更新器基类及其中间件适配。 |

## ROS 2 边界

当前框架对外的话题和服务均为零。构造 MoveItSceneManager 只创建 PlanningScene。两个后端支持在未调用 rclcpp::init 的进程中使用。监控类可通过 MoveIt 后端的 CMake 目标使用。上游 PlanningSceneMonitor 的 ROS 构造函数会启动 TF 监听，OccupancyMapMonitor 的默认 ROS 构造函数会注册地图读写服务。

后续若需要开放 ROS 2，可先提供同步增删改环境障碍物的服务，再按跨进程读取需求增加场景查询。名称、消息类型和发布频率留到实现通信层时确定。
