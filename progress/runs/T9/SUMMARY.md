# T9 里程碑 A · 静态路网与窄道脱困回放

## 输入与复现命令

基线 `471d7ae`，2026-12-13，Ubuntu 22.04.5，i5-1135G7，GCC 11.4.0，C++17，CMake/CTest 3.22.1，Python 3.10.12。离线静态回放读取种子 42 的完整合成地形。两种搜索共用 2 m × 1.2 m 车体、最小半径 2.5 m、启用原地转向的底盘及 T2/T3 默认检查和费用。起步无挡位。T7 默认 64 个 Halton 点，T8 半径 5 m，T5 以起点为锚、1 m 步长的 A*。均从实际上一末姿和挡位连续回放至目标。每场景每种设置查询一次。

```sh
cmake -S . -B build/offline -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-g -O1"
CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --verify
ctest --test-dir build/offline -C Debug -R '^T9_' --output-on-failure
build/offline/mvp all build/static
python3 scripts/plot_mvp.py build/static build/static/mvp.svg
build/offline/mvp D build/static512 512
cmp build/static/mvp.csv progress/runs/T9/mvp.csv
cmp build/static/mvp.svg progress/runs/T9/mvp.svg
cmp build/static512/mvp.csv progress/runs/T9/D512.csv
```

基线 10/10。为加快反复回归，后续 Debug 启用一级优化并保留断言。最终全量 11/11、专项 1/1，上述命令退出 0。验收用 `python3 scripts/bootstrap.py --finish T9`，见[自动回执](report.json)。

## 验收 A 的期望与实测

C、C_exit、C_no_bay 都从 (14.9,24.1,北) 到 (14.9,4.1,南)。[原始 C](../../../design/CONTRACTS.md) 的终点在开阔区内，另测开阔区仅占 y∈[6,10) 的 C_exit，使目标位于南侧窄出口。无湾对照整段仅 1.6 m 宽，车头只允许南北两档，不能靠连续小转角完成调头。没有向搜索传入中途目标。

- 原图及湾外目标的稀疏路径均保持朝北倒退 15.2 m，在 (14.9,8.9) 合法原地调头 π，再朝南前进 4.8 m。湾外目标共 8 个动作，T8 展开 18 次。去掉调头湾后两种搜索均穷尽图返回 no_path，未输出轨迹。
- [图](mvp.svg)按真实轨迹样本绘制，灰线只表示邻接，分裂标记并排显示，原地转向弧半径仅用于显示。[专项](../../../tests/T9_mvp.py)核对两种搜索的接点、位移方向、动作顺序、朝向与图层。初版测试只留每类最后一支箭头，修正后又把 -270° 与 90° 判成不同，均触发断言。现按顺序对四支箭头做周期角比较。

## 验收 B 的期望与实测

[mvp.csv](mvp.csv) 记录起终姿态、节点与有向边数、两种搜索的可达性、失败原因、连续回放费用、展开量及稀疏动作数。各例都从空图构建。

| 场景 | 节点 | 有向边 | T8 费用 | T5 费用 |
|---|---:|---:|---:|---:|
| A | 54 | 156 | 36.132723 | 29.092368 |
| B | 183 | 344 | 34.983308 | 15.555556 |
| C | 15 | 28 | 47.168474 | 47.506040 |
| C_exit | 18 | 42 | 47.430182 | 47.770846 |
| C_no_bay | 14 | 16 | 无路 | 无路 |
| D | 21 | 24 | 无路 | 49.351235 |

四例共同成功，一例仅稠密成功，一例共同无路，没有超时或非法回放。B 的稀疏费用约为稠密的 2.25 倍。D 默认抽样下，东部通道相邻候选的距离超过连接半径，未形成完整路线。[仅将补点预算提高至 512](D512.csv) 后得到 91 个节点和 260 条边，T8 费用 55.498216，T5 仍为 49.351235。

## 局限与下一步

结论仅覆盖给定合成场景、端点和有限搜索配置。静态回放没有模拟视野、实时更新、动力学或实车。增加补点有额外构图成本，未据此推出任务收益。下一项为 T10 坐标配准、方向插值与分块存储。
