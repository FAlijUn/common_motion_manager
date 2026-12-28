# 宇树 G1 Rev 1.0

本体 [g1_29dof_rev_1_0.urdf](urdf/g1_29dof_rev_1_0.urdf) 有 29 个可动关节，根链接为 `base_link`。双臂止于 `left_wrist_yaw_link` 和 `right_wrist_yaw_link`，不包含手掌或手指。

手部文件位于 `robot_tools/model/unitree_g1/urdf/`。每份 URDF 用同侧腕部的空链接作为根，保留原模型的手掌固定关节及其安装位姿。腕部的几何和惯量仅保存在本体中。

| 部件 | 左手 | 右手 | 每只手的可动关节数 |
| --- | --- | --- | ---: |
| 固定橡胶手 | `g1_left_rubber_hand.urdf` | `g1_right_rubber_hand.urdf` | 0 |
| 灵巧手 | `g1_left_dexterous_hand.urdf` | `g1_right_dexterous_hand.urdf` | 7 |

上游两份整机模型的腰部和双踝共 6 个俯仰、侧倾关节限值不同。本体沿用标准版的 `effort="35"`、`velocity="30"`，原灵巧手版对应值为 50 和 37。

在 ROS 2 Humble 工作区中构建并检查各部件：

```bash
colcon build --packages-select robot_description robot_tools
source install/setup.bash
check_urdf "$(ros2 pkg prefix --share robot_description)/urdf/unitree_g1/urdf/g1_29dof_rev_1_0.urdf"
for model in "$(ros2 pkg prefix --share robot_tools)"/model/unitree_g1/urdf/*.urdf; do
  check_urdf "$model"
done
```

模型源自[宇树 G1](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)，取自 [cuRobo 的模型副本](https://github.com/NVlabs/curobo/tree/163e335cbfc559b6cec48dbcb9d82e4375ea2f70/curobo/content/assets/robot/g1)。网格路径已改为 ROS 2 的 `package://` 地址。模型许可见 [LICENSE](LICENSE)。
