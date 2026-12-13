# 窄谷 C 从空图自主脱困

2026-12-13 · T20 后的补充实验 · 基线 [80c7d17](https://github.com/CQULzz/nav_goal/tree/80c7d174b3531b3aba2ffcaae763e4a0d0a0a39a)

原版 XYθ 在第 0 步停止。修复后，车辆自行倒车约 16 m，在调头湾内转向 180°，再前进约 4 m，以规定朝向到达。删除调头湾后，同一起点、同一目标下车辆倒退约 18 m 并保持朝北停车。此时距目标仍有 2 m，航向相差 180°，计为未到达。

![有湾修复前后和无湾对照的里程计轨迹](comparison.png)

## 为什么原先找不到路

起点为 (14.9, 24.1) 朝北，目标为 (14.9, 4.1) 朝南。谷宽 1.6 m，车辆长 2 m、宽 1.2 m。车头朝北和朝南都能放入通道，在通道里却无法从一个朝向转到另一个。原先的前沿探测只看车头方向，朝南的探测点被分给了无法到达的朝南状态。车头朝北、可以倒车的状态没能入选。

[前沿选择](../../src/frontier.cpp)现在允许全周传感器在原有方案不可用时向车尾探测。到达候选点仍使用实际车头朝向，要求有效倒车位移、倒挡到达和已知地面上的可执行路径。目标和可用正向前沿优先。第一步没有已知调头点，沿用风险惩罚，记录为 `risky=1`。严格拒绝风险的配置会停车。关闭后向观测、遮挡、排除候选或耗尽搜索预算的边界见[专项测试](../../tests/T14_rear.cpp)。

## 离线对照

- 种子 42，空图启动，5.3 m 全周观测，最多 100 步。为原版添加同一对起终姿后，[首帧](offline/original_C.csv)与[修复版](offline/C.csv)的 312 个观测格摘要相同。有湾与[无湾](offline/C_no_bay.csv)前四帧相同，第五帧起才看到不同的几何。两组均无强制动作，已知图检查和独立真值检查违规均为 0。
- 使用原 T17 协议复跑 36 行。[修复后数据](offline/baselines.csv)与[原始归档](../../progress/runs/T17/baselines.csv)按场景、种子、模式和方法比对，排除机器耗时后只有 C 的三条独立闭环发生变化。XYθ、dense、max2d 均由起点停止变为 14 步到达。mean2d 将谷内八向分数取平均得到 0.20，低于 0.35 的保留门槛，仍在起点停止。未调整对照组门槛。
- `python3 scripts/reproduce.py` 退出码 0，25 项回归和 T20 样本复现通过。新增[配对闭环测试](../../tests/T16_valley.py)直接核对自主动作、观测差异和终态。原始 T17、T20 报告保持不变。

在仓库根目录执行以下命令可单独重跑。

```bash
cmake -S . -B build/valley -DCMAKE_BUILD_TYPE=Release
cmake --build build/valley --target replay compare T14_rear -j2
ctest --test-dir build/valley -R 'T14_rear|T16_valley' --output-on-failure
python3 scripts/replay.py --binary build/valley/replay --scene C --output build/valley/bay
python3 scripts/replay.py --binary build/valley/replay --scene C_no_bay --output build/valley/control
python3 scripts/compare.py --exe build/valley/compare --output build/valley/baselines.csv
```

## CMU AEDE 实测

| 场景 | 版本 | 运动动作 | 倒车 | 调头 | 前进 | 末端位置误差 | 终态 |
|---|---|---:|---:|---:|---:|---:|---|
| 有湾 | [原版](results/original_C/steps.csv) | 0 | 0 | 0 | 0 | 20 m | 无可达前沿 |
| 有湾 | [修复](results/fixed_C/steps.csv) | 14 | 16.00 m | 4 × 45° | 4.00 m | 0.92 mm | 到达 |
| 无湾 | [原版](results/original_CNoBay/steps.csv) | 0 | 0 | 0 | 0 | 20 m | 无可达前沿 |
| 无湾 | [修复](results/fixed_CNoBay/steps.csv) | 9 | 18.00 m | 0 | 0 | 2.001 m | 前沿耗尽，停车 |

[有湾复跑](repeat/fixed_C/steps.csv)和[无湾复跑](repeat/fixed_CNoBay/steps.csv)使用加入超时诊断后的最终版本。每一步的动作和原因与首轮一致。[六组汇总](summary.csv)含四次主试验及这两次复跑。另一次复跑漏传无湾参数，世界文件显示实际为有湾，未纳入配对，已按正确场景重跑。驱动现会拒绝与输出目录标识冲突的场景参数。

- **输入隔离。** [自建 Gazebo 世界](world.py)逐格比对 150 × 150 个 T1 几何标签。[驱动](run.py)使用 ROS 2 Humble、Gazebo Classic 11 和 CMU AEDE [vehicleSimulator](https://github.com/HongbiaoZ/autonomous_exploration_development_environment/blob/158e67b31b644ed1e8b06eb1d7f70e183cc62591/src/vehicle_simulator/src/vehicleSimulator.cpp)。本机该程序的 SHA-256 为 `ff106e241f3effcefc70c179960f7c709586d31b98f91f567766e9a1164c07db`。新旧版使用同一[桥接程序](bridge.cpp)，只输入起终姿、时间、测量位姿和当前观测格，无地图、场景名、预设倒车距离或中途点。
- **观测与执行。** 水平激光 15 Hz、360°、1441 束、最大量程 5.3 m，世界轴对齐。按相邻束中较短的可见范围判定 0.2 m 栅格中心，自由空间在命中前留 2.5 cm，沿射线越过命中点 1 mm 取障碍格。两版使用相同栅格化规则。假设平地，可见自由格八向分数统一为 0.9。每步停车取新扫描，测量位姿距格心超过 2.5 cm 或偏航档超过 0.004 rad 即中止。发出动作前从未吸附的测量位姿再检查一次。到达要求位置误差小于 5 cm 且航向误差小于 0.02 rad。
- **复核。** [复算程序](verify.py)由激光数据重建六次运行的 52 次决策，包括终止决策。初始栅格摘要全部相同，未发现把墙标为空地或把空地标为墙的格子。[独立几何检查](audit.py)核对 Gazebo 位姿、里程计和四个正交方向的测距。18,609 个里程计样本未检出车体接触墙面。按采样间线性平移与最短角插值，矩形车体与墙体净距的保守下界约 9.55 cm。修复版有湾首次转向时 y 为 8.101 m，终点航向误差约 0.0077°。
- **结论范围。** AEDE 由速度积分并设置 Gazebo 模型位姿，碰撞统计来自独立几何检查。未测试轮胎、刹车、坡面、打滑、传感器噪声或实车。毫米级误差只描述仿真终态。同一地图的重复运行不能估计跨场景成功率，也不覆盖 X2 的八向预测接入和 X3 的三维动力学验收。

## 复核归档激光与里程计

从仓库根目录运行。需要本地有原版 Git 对象、CMake、G++、Python 和 NumPy。仅重绘时另需 Matplotlib、Noto Sans CJK 和 fontTools。归档里程计使用无损压缩 `track.csv.gz`，脚本也可直接读取新生成的 `track.csv`。以下命令不启动 ROS。

```bash
root="$(git rev-parse --show-toplevel)"
tmp="$(mktemp -d)"
mkdir "$tmp/original"
git archive 80c7d174b3531b3aba2ffcaae763e4a0d0a0a39a | tar -xf - -C "$tmp/original"
cd "$root/research/valley_c"
NAV_GOAL="$tmp/original" TRIAL="$tmp/old" bash build.sh
NAV_GOAL="$root" TRIAL="$tmp/new" bash build.sh
python3 -B verify.py results --repeat repeat --original "$tmp/old/bridge" --fixed "$tmp/new/bridge" --expect-fix > "$tmp/check.csv"
diff -u summary.csv "$tmp/check.csv"
python3 -B plot.py results "$tmp/comparison.png"
```

## 重新运行外部仿真

沿用上段的目录和二进制。需安装 Gazebo Classic 11、gazebo_ros 插件、ROS 2 Humble 及 AEDE 的 vehicle_simulator。先加载 Humble 与已构建工作区的 install/setup.bash，或配置 [env.sh](env.sh) 中可选的 AEDE_CACHE。使用空闲的本机 ROS 域。只在独立命名空间下向 `/pilot/sim_velocity` 发送仿真速度。输出目录须尚不存在。

```bash
source ./env.sh
TRIAL="$tmp/old" python3 -B run.py "$tmp/data/original_C" --domain 173
TRIAL="$tmp/old" python3 -B run.py "$tmp/data/original_CNoBay" --domain 175 --no-bay
TRIAL="$tmp/new" python3 -B run.py "$tmp/data/fixed_C" --domain 177
TRIAL="$tmp/new" python3 -B run.py "$tmp/data/fixed_CNoBay" --domain 179 --no-bay
python3 -B verify.py "$tmp/data" --original "$tmp/old/bridge" --fixed "$tmp/new/bridge" --expect-fix
```

独立仿真的采样数、耗时和跟踪误差可浮动。动作数不包括最终停车行。首轮、复跑及归档复核均以退出码 0 结束。
