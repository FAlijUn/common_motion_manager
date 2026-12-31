# robot_common

`robot_common::TripleBuffer<T>` 用于单生产者、单消费者（SPSC）之间传递最新的完整快照。生产者可以连续发布，消费者会跳过尚未读取的中间帧。需要逐条处理的事件请使用队列。

## 使用方式

在 `package.xml` 中添加 `<depend>robot_common</depend>`，在 CMake 中链接头文件库。

```cmake
find_package(robot_common REQUIRED)
target_link_libraries(my_target PRIVATE robot_common::robot_common)
```

## 关节与 IMU 反馈

[RobotState](include/robot_common/robot_state.hpp) 和硬件层的 `HardwareState` 共用
[StateFrame](include/robot_common/state_frame.hpp) 的存储。数据直接写入 ROS 2 官方消息，进程内仍通过三缓冲交换，不要求启动话题发布器。

- `joints` 是一条 `sensor_msgs::msg::JointState`，`name[i]`、`position[i]`、`velocity[i]` 和 `effort[i]` 对应同一关节。旋转关节使用 rad、rad/s、N·m，移动关节使用 m、m/s、N。
- `imus` 为 `std::vector<sensor_msgs::msg::Imu>`，通过 `header.frame_id` 区分传感器。读取端初始化时可以传入固定的 IMU 坐标系列表。尚未采集的分量对应的协方差数组首元素为 `-1`，全零表示协方差未知。MuJoCo 的 `HardwareState::imus` 按 `hardware.imu_frames` 的配置顺序采样，未配置时为空。任务层的 `RobotState` 仍只接收关节反馈。
- `sequence` 用于识别跳帧，`stamp` 使用单调时钟判断本机数据时效。消息的 `header.stamp` 保留数据源提供的时间，未提供时为零。发布到 ROS 话题前应按实际采样时间填写消息头。

[RobotStateReader](include/robot_common/robot_state_reader.hpp) 由具体数据源实现 `try_acquire()`。
构造时传入装配后模型的有序关节名列表。每个名称必须非空且唯一，切换控制器不改变该顺序。
更换模型或读取端后需重新解析索引。查询未知关节会抛出 `std::out_of_range`。

```cpp
#include <robot_common/robot_state_reader.hpp>

// reader 由宿主注入。任务初始化时解析名称、分配一次存储。
const auto index = reader.joint_index("waist_yaw_joint");
auto state = reader.make_state();

// 单个任务线程按需获取最新未读帧。
if(reader.try_read(state))
{
  const double position = state.joints.position[index];
  const double velocity = state.joints.velocity[index];
  const double effort = state.joints.effort[index];
  for(const auto& imu : state.imus)
  {
    if(imu.header.frame_id == "imu_in_pelvis" && imu.angular_velocity_covariance[0] != -1.0)
    {
      const double gyro_z = imu.angular_velocity.z;
    }
  }
}
```

`make_state()` 在初始化时写入关节名称、IMU 坐标系并分配数组。运行时只复制数值。无新帧、关节数组不完整、名称顺序不符、IMU 布局不匹配或关节反馈包含 NaN 或无穷值时，
`try_read()` 返回 `false`，保留原快照。输出尺寸错误时不会消费新帧。首次成功前的默认值不能用作实际反馈。
首次读取成功后，任务可用 `state.is_stale(timeout)` 根据 `stamp` 判断快照是否过期，`sequence` 用于识别跳帧。

## 三缓冲示例

```cpp
#include <robot_common/robot_state.hpp>
#include <robot_common/triple_buffer.hpp>

const std::vector<std::string> names{ "waist_yaw_joint" };
robot_common::TripleBuffer feedback{ robot_common::RobotState(names) };

// 硬件接收线程
void publish_state(double q, double dq, double tau)
{
  auto& frame = feedback.write_buffer();
  frame.joints.position[0] = q;
  frame.joints.velocity[0] = dq;
  frame.joints.effort[0] = tau;
  frame.stamp = std::chrono::steady_clock::now();
  feedback.publish();
}

// 控制线程，state 按相同布局预分配
bool read_state(robot_common::RobotState& state)
{
  return feedback.try_acquire() && state.copy_values_from(feedback.read_buffer());
}
```

首次发布前，`read_buffer()` 返回初始化值，`try_acquire()` 返回 `false`。没有新帧时，消费者继续持有上一帧。需要检测反馈超时时，可在快照中记录采样时间。

## 线程与存储约定

- 每个实例只允许一个写线程和一个读线程。反馈和指令双向传输时，各用一个实例。销毁前先停止两个线程。
- 写引用只用到 `publish()` 为止。下次拿到的写槽可能包含更早的数据，每次都要写入完整快照。CAN 分包到达时，先在接收线程中组帧，再写入并发布。
- 读引用可用到下一次成功的 `try_acquire()` 为止。只在本周期使用时，可以直接用 `const auto&` 读取，省去示例中的赋值。
- 三个槽位分别供写入、交换和读取使用。交换槽位时，索引和新帧标志通过同一个无锁原子变量传递。`acq_rel` 保证读方看到已完成的写入，也保证写方复用读槽前，读方已结束访问。
- 槽位交换不会分配内存或复制 `T`。动态长度数据可以在启动前用 `robot_common::TripleBuffer<std::vector<double>> feedback(std::vector<double>(29, 0.0));` 初始化三个槽位，运行时按下标填充。各槽位的可变数据应独立存储。

## 编译和测试

在已加载 ROS 2 环境的工作空间中运行以下命令。

```bash
colcon build --packages-select robot_common --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select robot_common
colcon test-result --test-result-base build/robot_common --verbose
```
