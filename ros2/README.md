# X2 · ROS 2 八方向观测与调试轨迹 v1

`nav_goal_ros` 在一次任务中接收已同步的八方向观测，对每个被处理的输入回复一次。`MOVE` 只含当前观测图上复核过的第一段，节点没有速度、转向或换挡控制话题。合成输入和单步结果可用于接线前验证。

## 构建与示例

从本仓根目录运行。实测 Ubuntu 22.04、ROS 2 Humble、CMake ≥ 3.21、C++17 和系统 Python 3。需要 `colcon` 的 CMake/ROS/test-result 扩展。ROS 依赖见 [package.xml](nav_goal_ros/package.xml)，包括 ament_cmake、rosidl_default_generators/runtime、rclcpp、rcl_interfaces、std_msgs、geometry_msgs。测试还用 ament_cmake_gtest、rosgraph_msgs，示例用 rclpy 和 ament_index_python。保留本仓目录结构，包内 CMake 会静态链接同一份核心库。无需另一个源码工作区。

```bash
# 离线回归，可在没有 ROS 的环境独立执行
python3 scripts/bootstrap.py --verify
ctest --test-dir build/offline -C Debug -R '^X2_ros_adapter$' -V

# 从干净终端加载系统 ROS，运行真实联编、话题测试和安装后收发
source /opt/ros/humble/setup.bash
python3 scripts/check_ros.py --output build/ros_build.txt
```

[验收脚本](../scripts/check_ros.py)每次在 `build/ros2-*/` 下新建独立工作区，限定本机通信并选用 20–99 的随机域。它检查构建、测试和结果命令的退出码，核对四个 GTest 用例，再用安装后的 Python 发送端启动独立 C++ 进程，加载 YAML 并收发一帧。外层 CTest 也计入 colcon 汇总。实际命令和安装目录见输出的 `--install-base`。

也可自行构建到固定目录。先选一个空闲的本机域。示例只发一次，根据进程号隔离两条话题，退出时关闭自己启动的节点。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
MAKEFLAGS=-j2 colcon --log-base build/x2/log build --base-paths ros2 \
  --packages-select nav_goal_ros --build-base build/x2/build --install-base build/x2/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source build/x2/install/local_setup.bash
ros2 run nav_goal_ros flat_scan.py
```

[示例输入](nav_goal_ros/examples/flat_scan.py)为 651 个八向均为 0.9 的格心。上次行驶挡位为倒挡，车头向东，从 (0.1, 0.1) 前往 (2.1, 0.1)。期望得到换入前进挡、长度 2 m 的一段。自行发布观测时单独启动节点。

```bash
ros2 run nav_goal_ros debug_node --ros-args --params-file ros2/nav_goal_ros/config/debug.yaml
```

## 话题与时钟

输入 `observation` 和输出 `debug_trajectory` 都是相对话题，QoS 为 Reliable、Volatile、KeepLast(1)。快速连发可能替换尚未处理的帧。固定回放应收到同序回复再发下一帧。用 `-r` 重映射，或以命名空间隔离不同任务。

- [Observation](nav_goal_ros/msg/Observation.msg) 的 `schema_version=1`。上游将传感器观测、实测车心姿态 `pose`、固定目标 `goal` 和实测挡位 `gear` 对齐至同一采样时刻，写入同一消息。节点不做异步近邻匹配或 TF 查询。`header.frame_id` 固定为 `map`，描述位姿和目标参考系。`frame_seq` 为单一来源的无符号 64 位序号。
- 发送端和接收端使用同一 ROS 时钟。仿真双方设 `use_sim_time:=true` 并等待同一 `/clock`。默认用系统时间。以整数纳秒检查 `0 ≤ now − header.stamp ≤ max_age_ms × 10⁶`。秒数非负，纳秒字段小于 10⁹。允许首帧从零开始。通过检查后才将时间转换为浮点秒供建图。
- 序号和时间戳各自严格递增，允许跳号。只在整帧通过时推进，拒收后可修正同序帧重发。换目标、重置序号或时钟回拨后开启新进程，避免混用地图和已走记录。
- [启动参数](nav_goal_ros/config/debug.yaml)中 `max_age_ms` 默认为 500，须非负。`supports_pivot` 和 `rear_observation` 均默认关闭。只有车辆允许原地转向且确有后向观测时，才能复用 C 的两项开启配置。后向观测开关控制后向前沿搜索，倒车仍需独立的位移约束和扫掠检查。三个适配参数启动后只读。

## 坐标和缺测

`pose`、`goal` 和输出轨迹均为 `geometry_msgs/Pose2D`，以车体矩形中心为参考，单位 m、rad。地图 x 东 y 北，车头向东为零，逆时针为正。格宽 0.2 m，原点 (0,0) 在格外边界，按 floor 索引，格心为 `((i+0.5)/5, (j+0.5)/5)`。坐标分量须有限且绝对值不大于 10⁷ m，为格点邻域运算预留整数范围。

| [DirectionalCell](nav_goal_ros/msg/DirectionalCell.msg) 与输入开关 | v1 含义 |
|---|---|
| `x_m, y_m` | `body_coordinates=false` 为地图绝对位置。为真时是相对车心的前、左偏移量。 |
| `scores[8]` | `body_headings=false` 时按东、东北、北、西北、西、西南、南、东南排列。为真时从车头开始，逆时针每 45° 一档。两个开关独立。 |
| `known_mask` | 位 k 为 1 表示第 k 档有测量。所有分数含占位值都须有限且在 [0,1]。实测零分保留，缺测不更新已有证据。车体系方向插值时任一正权来源缺测则该档未知。 |
| `hard_obstacle` | 即使掩码为零，硬墙仍否决该格。同一帧重复格由 T11 融合，硬墙优先。 |
| `pivot_allowed, forbid_westward` | 原地转向的地形许可和世界系向西位移禁令。分数描述车头方向，通过性不等于有独立的倒车动力证据。 |

[适配器](nav_goal_ros/src/adapter.cpp)复用 T10 空间和角通道配准、T11 融合及 T16 在线格点图。有效通道的初始支持量为 1，融合参数 `σ₀=1, β=0, γ=1, precision_cap=1`。车体长 2 m、宽 1.2 m，最小行驶转弯半径 2.5 m。沿用 T16 精确接图，格点从首帧所在格心起每隔 2 m 排列，测试姿态采用 45° 的整数倍。未对连续里程计做吸附，偏离格点可能无法接图。节点只看到已交付格，真值仅用于测试端生成传感器帧。

## 回复语义

[DebugTrajectory](nav_goal_ros/msg/DebugTrajectory.msg)携带原始 Header 和序号、地图版本、原因及风险标记。缺少已验证退路的探索段可能标为 `risky`。每次最多给出一段，各采样点按执行顺序排列，无速度和采样时刻。

| 状态 | 行为 |
|---|---|
| `REJECTED` | 协议、时间、目标或数据无效。`future/stale` 表示未来或过期，`sequence/order` 表示序号或时间未递增。空数组拒收。保留上次已接收状态，挡位仅回显。 |
| `STOP` | 已接收，当前没有可验证动作，如车头方向缺测导致 `invalid_pose`。 |
| `REACHED` | 已接收，目标已到达。 |
| `MOVE` | 仅此状态有采样点，包括起点和终点。`FORWARD/REVERSE` 的长度均为正，`PIVOT` 长度为零。`delta_yaw_rad` 是有符号车头转角。 |

挡位 `NONE=0, FORWARD=1, REVERSE=2`。首次挂挡和原地转向不算换挡，转向保持上次行驶挡位。仅当前进与倒车互换时 `gear_changed=true`。其余状态动作均为 `HOLD` 且轨迹为空。仅在下一接收帧的车心位置、航向、挡位吻合上一段终点时按 T16 标记已走，容差为 10⁻⁸ m 和 10⁻⁹ rad。端点吻合是固定帧回放的反馈假设，不能据此验证实车的连续运动。

消息与本目录新增适配文件的再分发条款见 [LICENSE](nav_goal_ros/LICENSE)，不改变仓内原有代码和第三方依赖的许可。
