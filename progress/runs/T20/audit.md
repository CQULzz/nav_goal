# T20 离线证据核对表

审计对象为 [交付报告](../../DELIVERY_REPORT.md)。[离线入口](../../../scripts/reproduce.py)先核对 T0 至 T19 的任务依赖、回执及摘要，再运行全部快测。验收后还会核对 T20 回执。仅核对档案用 `python3 scripts/reproduce.py --audit-only`，不会启动构建。

| 问题 | 原始依据 | 重新计算与失败条件 |
|---|---|---|
| 抽样能否漏路 | [静态主表](../T9/mvp.csv)和[增加补点](../T9/D512.csv) | 逐场核对采样数和状态。双方成功且稠密代价为正才计算费用比。无路必须无费用。 |
| 能否倒车脱困 | [闭环表](../T16/episodes.csv)和[自主过程](../T16/D_free.csv) | 分列指定前缀长度、总步数与倒车距离。检查已知区和真值复核。停止不计到达。 |
| 如何计通道 | [四组对照](../T17/baselines.csv) | 同帧按场景核对观测摘要。固定有序通道按分子分母相加，反向误连单列。闭环仅统计独立运行。 |
| 功能变化是否可归因 | [消融](../T18/ablation.csv)和[版本化配置](../../../configs/ablation_v1.json) | 逐行核对配置、种子、地图摘要和单因素差分。真实复核失败不能标成功。16 档仅比较局部动作。 |
| 全程是否更快 | [计时明细](../T19/timing.csv)和[报告](../../../research/performance.md) | 重算配对中位比、查询数和分位数。核对分项互斥与预算。失败、超时纳入总数。报告须可从原表还原。 |

## 复跑范围

[专项测试](../../../tests/T20_delivery.py)包括破坏链接、数据列、表格数字和样本身份的反例。全量复现另跑静态 C、在线 D_free 及逐步轨迹、T17 快测 21 行、T18 快测 10 行、T19 快测 4 行。新旧结果按实验标识匹配，计数、离散结果和摘要要求相同。连续量容差为相对 1e−8 或绝对 1e−7。性能按种子、廊长、湾和规划器匹配，重新检查原始时间和分位数，但不要求机器、构建类型、启动时刻、运行次序、内存和计时相同。每批的时刻仍须含时区，运行次序须符合本批配对计划。

## 补充文件摘要

以下 SHA-256 按 LF 行尾计算。其余原表由各任务的 report.json 覆盖。审计只核对仓内引用和实验数据，不能验证文献真实性或硬件性能。

```text
8ab40ffbb798a609a57e6e6ee329aa94142c82b16a673d274c31e27db754b02e  progress/DELIVERY_REPORT.md
0d05209700c83ca88050f48ede9e48f5a83f2a4a46b8d0ae040446049a8208aa  progress/runs/T9/mvp.csv
dd8278b9aec14a090365fbd117ffebaf504b38520ee6f88ef5209ecf2439f342  progress/runs/T9/D512.csv
5e81c6421b13e1a71ce1f66c15e2db71e3b0ae88892130c00a408f15b7959bf3  progress/runs/T16/D_free.csv
f4fcd45733fdb0012b9f2f670752d22e5e75780364c7a4e54c9a9a41a0a958c6  configs/ablation_v1.json
52b2e60a3eb3a72b145c4606177d2a7f1e85966dd82ca59522a9bddb335190c1  research/performance.md
```
