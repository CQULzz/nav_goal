# 当前进度

离线主线已完成，按需指定 X 任务

运行 `python3 scripts/bootstrap.py` 查看任务全文并复测。先看[断点](HANDOFF.md)和[决策](DECISIONS.md)。
本页由脚本按验收回执生成，手动打勾无效。X 线的前置满足后仍需对应环境。

| 编号 | 模块 | 前置 | 验收 |
|---|---|---|---|
| T0 | 协作底座与航向契约 | — | [已验收](runs/T0/SUMMARY.md) · [测试](runs/T0/report.json) |
| T1 | MVP · 四类合成地形与真值查询 | T0 | [已验收](runs/T1/SUMMARY.md) · [测试](runs/T1/report.json) |
| T2 | M2 · 连续足迹与转向门控 | T1 | [已验收](runs/T2/SUMMARY.md) · [测试](runs/T2/report.json) |
| T3 | M2 · 运动基元、换挡与有向代价 | T2 | [已验收](runs/T3/SUMMARY.md) · [测试](runs/T3/report.json) |
| T4 | M3 · 旋转强连通分量与节点分裂 | T3 | [已验收](runs/T4/SUMMARY.md) · [测试](runs/T4/report.json) |
| T5 | 基线 · 稠密 XYθ 状态搜索 | T3 | [已验收](runs/T5/SUMMARY.md) · [测试](runs/T5/report.json) |
| T6 | M3 · 方向瓶颈、门户与调头候选 | T4 | [已验收](runs/T6/SUMMARY.md) · [测试](runs/T6/report.json) |
| T7 | M3 · 有向覆盖、桥接与捷径准入 | T5 T6 | [已验收](runs/T7/SUMMARY.md) · [测试](runs/T7/report.json) |
| T8 | M3/M5 · 可执行稀疏路径搜索 | T7 | [已验收](runs/T8/SUMMARY.md) · [测试](runs/T8/report.json) |
| T9 | 里程碑 A · 静态路网与窄道脱困回放 | T8 | [已验收](runs/T9/SUMMARY.md) · [测试](runs/T9/report.json) |
| T10 | M1 · 坐标配准、方向插值与分块存储 | T1 | [已验收](runs/T10/SUMMARY.md) · [测试](runs/T10/report.json) |
| T11 | M1 · 置信融合与有限视场观测 | T10 | [已验收](runs/T11/SUMMARY.md) · [测试](runs/T11/report.json) |
| T12 | M4 · 增量更新与区块到边的倒排索引 | T9 T11 | [已验收](runs/T12/SUMMARY.md) · [测试](runs/T12/report.json) |
| T13 | M4 · 保护锚点与有向剪枝 | T12 | [已验收](runs/T13/SUMMARY.md) · [测试](runs/T13/report.json) |
| T14 | M5 · 前沿虚拟边与无退路风险 | T13 | [已验收](runs/T14/SUMMARY.md) · [测试](runs/T14/report.json) |
| T15 | M5 · 倒车回溯、局部子目标与换路滞回 | T14 | [已验收](runs/T15/SUMMARY.md) · [测试](runs/T15/report.json) |
| T16 | 里程碑 B · 有限观测单任务闭环 | T15 | [已验收](runs/T16/SUMMARY.md) · [测试](runs/T16/report.json) |
| T17 | 对照 · 二维选点后附方向与稠密规划 | T16 | [已验收](runs/T17/SUMMARY.md) · [测试](runs/T17/report.json) |
| T18 | 消融 · 方向分裂、种子、剪枝和退路 | T17 | [已验收](runs/T18/SUMMARY.md) · [测试](runs/T18/report.json) |
| T19 | 性能 · 单次任务的构图成本与收益边界 | T18 | [已验收](runs/T19/SUMMARY.md) · [测试](runs/T19/report.json) |
| T20 | 里程碑 C · 离线复现与研究结论审计 | T19 | [已验收](runs/T20/SUMMARY.md) · [测试](runs/T20/report.json) |
| X1 | 论文 · 文献真实性和创新边界核验 | T0 | [已验收](runs/X1/SUMMARY.md) · [测试](runs/X1/report.json) |
| X2 | 集成 · ROS 2 八方向输入与轨迹适配 | T16 | [已验收](runs/X2/SUMMARY.md) · [测试](runs/X2/report.json) |
| X3 | 仿真 · 三维动力学与倒车成对试验 | X2 T17 | 未验收 |
| X4 | 数据 · 真实野外离线回放与建图压力测试 | T11 | 未验收 |
| X5 | 论文 · 汇总全链路证据与局限 | T20 X1 X3 X4 | 未验收 |
