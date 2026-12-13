# T15 M5 · 倒车回溯、局部子目标与换路滞回

## 输入与复现命令

基线 `53ebf9d`，2026-12-13，Ubuntu 22.04.5，Intel i5-1135G7，GCC 11.4.0，C++17，CMake/CTest 3.22.1，Python 3.10.12。Debug 开启一级优化，保留断言。输入见[专项](../../../tests/T15_recovery.cpp)，实测见 [recovery.csv](recovery.csv)。

```sh
cmake -S . -B build/offline -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-g -O1"
CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --verify
ctest --test-dir build/offline -C Debug -R '^T15_' --output-on-failure
build/offline/T15_recovery > build/offline/recovery.csv
cmp build/offline/recovery.csv progress/runs/T15/recovery.csv
```

基线 16/16，全量 17/17，专项 1/1，以上命令退出码为 0。以 `python3 scripts/bootstrap.py --finish T15` 验收，见[自动回执](report.json)。

确定性 T1 A/C 局部快照，0.2 m 格，车体 2×1.2 m，最小转弯半径 2.5 m，显式支持原地转向。无随机输入。CSV 共 39 行，x、y、yaw 为本次局部动作的实际末姿，cost 为含本步的剩余真实费用，target 为当前前沿或调头点。无动作时坐标记 na。

## 验收 A 的期望与实测

- A 图从 (4.1,5.1,东) 到 (14.1,5.1,东)，以两次相反转向和 10 m 直行组成各条候选，地形权重 0，转向单价 20。T8 半径 0 时每次独立核对新增道路的费用。旧路 100，新路 95、90 均保持原先的 2.25 rad 首转，新路 89 改用 1.975 rad，恰好节省 10% 仍保持。禁止起点转向后先停，下一次才给出 10 m 直行的新路。
- 临时连接半径 10 m，五次 2 m 步进，剩余费用 10、8、6、4、2。重复请求未消费动作。位置满足而航向相差 π/2 时只给转向，转完才报告到达。过期视图不给动作。
- [局部动作测试](../../../tests/local_cases.hpp)验证长预算下相邻直行仍分开，倒车、两步顺时针转向、再前进逐次交付。最小半径倒车弧分别触发行程和角度上限，三段重放与整弧末姿和费用相同。窄谷转向、过小半径及非法上限均被拒绝。

## 验收 B 的期望与实测

- [回溯测试](../../../tests/recovery_cases.hpp)从 (14.9,24.1,北) 显式请求脱困，接图半径 0。距起点约 16.28 m 的近点只有向外边，T8 确认无路。实测九步共倒退 18 m 到 (14.9,6.1)，四个 45° 转向完成调头，随后前进 2 m 到原目标 (14.9,4.1,南)。逐步用 T3 从实际位姿与挡位复核。
- 第一次倒车后在格 (74,100) 新增硬墙，当前足迹仍合法，下一步倒车会撞墙。T12 撤边后立即 route_blocked，修复后再查 no_turnaround，两次均为零命令。
- C 图仅揭露 j<97，唯一前沿连续报告两次执行失败，接着三次均停止，第四次重新选到该前沿。未执行的失败指令未推进位姿。

## 局限与下一步

只返回规划数据。脱困请求和停滞报告由调用者触发，调头策略仅尝试当前航向档入湾的站点。进度确认按无噪声执行，偏离预期时重新接图。未验证控制延迟、实车或传感器闭环。下一项 T16 从空图开始做有限观测回放。
