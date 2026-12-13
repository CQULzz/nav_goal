# X2 集成 · ROS 2 八方向输入与轨迹适配

## 输入与复现命令

2026-12-13，基线 [2aeba34](https://github.com/CQULzz/nav_goal/tree/2aeba341d4a25bd3b54ad9737a1f2b1026107c96)。Ubuntu 22.04.5 x86_64，GCC 11.4.0，CMake/CTest 3.22.1，Python 3.10.12，ROS 2 Humble，rclcpp 16.0.18，rclpy 3.3.20，colcon-core 0.20.1。构建依赖、时钟和话题见 [v1 契约](../../../ros2/README.md)。

从仓库根目录运行。离线 Debug 使用已有的 `-g -O1` 配置。ROS Release 在空目录构建，只加载系统 Humble。命令、退出码及实测输出见 [ros_build.txt](ros_build.txt)。

```bash
cmake -S . -B build/offline -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-g -O1"
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --verify
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 ctest --test-dir build/offline -C Debug -R '^X2_ros_adapter$' -V
env -i PATH=/usr/bin:/bin HOME="$HOME" LANG=C.UTF-8 bash --noprofile --norc -c 'source /opt/ros/humble/setup.bash && python3 scripts/check_ros.py --output build/ros_build.txt'
CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --finish X2
```

## 验收 A 的期望与实测

期望单步轨迹与已有记录相符，拒收错误帧时不改变地图、任务游标和已走格。[离线专项](../../../tests/X2_ros_adapter.cpp)按种子 42、半径 5.3 m、全周视场生成可见格。规划端只收到当前帧，显式启用原地转向和后向探测。无强制动作。对照归档逐帧检查观测数、当前姿态、地图版本、动作及其长度、转角、端点、原因和风险标记。连续量绝对误差小于 10⁻⁸，挡位按输入与动作独立核对。

| 固定参考 | 匹配帧数，含终止帧 | 换挡次数 | 最终状态 |
|---|---:|---:|---|
| [D29 后的窄谷 C](../../../research/valley_c/offline/C.csv) | 15/15 | 1 | 到达 |
| [T16 自主选路 D_free](../T16/D_free.csv) | 57/57 | 2 | 到达 |

- C 经真实 DDS 收发也得到 8 段倒车共 16 m、4 段原地转向共 π rad、2 段前进共 4 m。转向保持倒挡，首次前进计一次换挡。到达帧没有动作样本。前 7 段标有退路风险。关闭后向探测和原地转向的默认配置在起点停车。
- 位置与角通道的四种组合通过。负坐标格、八档旋转、跨零插值、部分未知和零掩码硬墙均符合 T10。车头朝北时移除车体系第 0 档，即便保留正分，节点仍回复 `STOP/invalid_pose`。
- ROS 仿真钟固定在 11 s 加 42 ns。未来 1 ns 和过期 1 ns 均拒收，恰好 500 ms 接受。系统时钟下的过期车体系帧修正后同序重发成功。重复序号、重复时间、错误坐标系、非法挡位、空帧、换目标和末格非法分数等均拒收。拒止、位姿偏离或挡位不符都不会把建议段记作已走。

## 验收 B 的期望与实测

期望常规回归无 ROS 依赖，单独的 ROS 联编必须执行真实收发。基线 26/26。清空 ROS 环境后全量 27/27，专项 1/1，均退出 0。单独执行 [check_ros.py](../../../scripts/check_ros.py)，真实 colcon build、test、test-result 和安装后示例均退出 0。

[话题测试](../../../ros2/nav_goal_ros/test/adapter_test.cpp)通过 4/4。colcon 汇总为 5，含 1 个外层 CTest，零错误、失败、跳过。另用 `--gtest_repeat=5` 连续复跑，五轮均通过。安装后的 [Python 示例](../../../ros2/nav_goal_ros/examples/flat_scan.py)用默认 YAML 拉起独立 C++ 进程，651 格平地输入得到倒挡转前进挡、2 m、51 个采样点。节点不发布底盘指令。

初次联编通过后检查安装产物，发现运行时找不到 `libnav_goal.so`。已将核心库静态链接进节点，并把安装后跨进程示例加入验收。示例首轮使用了本机 Humble 订阅对象缺少的方法，改用节点的 `count_publishers`，在全新工作区完成复测。

## 局限与下一步

本次只测合成传感帧与 ROS 2 调试轨迹。上游负责时间对齐，单任务单来源。T16 精确接图要求位置落在起点格心对应的 2 m 格点上，连续里程计偏差可能导致找不到路径。端点与挡位回报不能验证中间的实际运动。本项没有接实车，也未复跑 CMU AEDE 或进行三维动力学实验。X3 的前置 X2 和 T17 满足后，可按指定另做三维动力学与倒车成对试验。
