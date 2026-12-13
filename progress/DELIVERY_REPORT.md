# 离线路网实验交付报告

**能在盲端倒退并改道，但不能保证每个窄谷都能主动脱困。** 自由选路的 D 找到了岔路，C 从盲端起步时没有找到可执行的探索前缀。**建图是否节省时间取决于回溯距离。** 在本批配对实验中，近湾均由稠密搜索占优，远湾较长的四个测点由增量格点图占优。

本报告对应 T20，数据及配置固定到 T19 提交 `01fd892` 及其历史。下表均由[审计程序](../scripts/delivery.py)从所引数据复算。[复现命令](../README.md)和[审计清单](runs/T20/audit.md)给出环境、样本与校验边界。

## 输入、输出和证据

| 模块 | 输入与处理 | 可检查输出 |
|---|---|---|
| [数据生成](../src/scenes.cpp) | 种子、半开边界和八向通行分数生成 A/B/C/D 及反例 | [合成场景](runs/T1/SUMMARY.md)和[坐标约定](../design/CONTRACTS.md) |
| [M1 观测](../src/observation.cpp) | 位姿与局部测量经[配准](../src/map.cpp)、[融合](../src/fusion.cpp)得到已知格、精度和版本 | [遮挡和时序](runs/T11/fusion.csv) |
| [M2 动作](../src/motion.cpp) | 地图、[车体](../include/nav_goal/model.hpp)与[挡位](../include/nav_goal/motion.hpp)、原语经[足迹检查](../src/footprint.cpp) | [动作费用及拒绝原因](runs/T3/SUMMARY.md) |
| [M3 建图](../src/sparsify.cpp) | 局部[旋转分量](../src/rotation.cpp)和[候选](../src/seeds.cpp)生成有向道路 | [静态搜索与连续回放](runs/T9/SUMMARY.md) |
| [M4 维护](../src/repair.cpp) | 新快照、变更块与历史有向边生成活动图，[剪枝](../src/prune.cpp)检查退路 | [重检](runs/T12/repair.csv)与[逐次删边复核](runs/T13/prune.csv) |
| [M5 导航](../src/navigator.cpp) | 实际姿态、已知图和目标经[前沿排序](../src/frontier.cpp)生成已验证的[局部动作](../src/local.cpp) | [逐步闭环](runs/T16/D_free.csv)与[停止原因](runs/T16/episodes.csv) |

T9 静态实验读完整地图。T16/T17 在线运行仅从当前观测增长[格点图](../src/lattice.cpp)，T18 固定裁剪观测，T19 单独隔离动作重用的代价。各自验证的模块组合不同，不能合并成同一套算法的总体成功率。

## 静态图能保留哪些路线

[T9 数据](runs/T9/mvp.csv)使用 64 个 Halton 补点，另列 [D 的 512 点复验](runs/T9/D512.csv)。基线为 [T5 状态晶格](../src/dense.cpp)，稀疏组为 [T8](../src/route.cpp)。仅在双方可行且基线费用为正时计算稀疏费用除以稠密费用。D 的两次结果表明抽样不足会漏路。

<!-- metrics:static -->

| 场景 | 补点数 | 稀疏费用 | 稠密费用 | 费用比 |
|---|---|---|---|---|
| A | 64 | 36.133 | 29.092 | 1.242 |
| B | 64 | 34.983 | 15.556 | 2.249 |
| C | 64 | 47.168 | 47.506 | 0.993 |
| C_exit | 64 | 47.430 | 47.771 | 0.993 |
| C_no_bay | 64 | no_path | no_path | — |
| D | 64 | no_path | 49.351 | — |
| D | 512 | 55.498 | 49.351 | 1.125 |

<!-- end -->

## 从空图起步会怎样

[T16 原表](runs/T16/episodes.csv)使用种子 42。D 与 sealed 设置了指定前缀，D_free 自主选路。sealed 到停止为止没有已证实的可用前沿，不能由此证明全图无路。

<!-- metrics:online -->

| 场景 | 指定步 | 动作总数 | 倒车 m | 终态 | 原因 |
|---|---|---|---|---|---|
| A | 0 | 10 | 0 | reached | reached |
| B | 0 | 21 | 0 | reached | reached |
| D | 10 | 56 | 24 | reached | reached |
| D_free | 0 | 56 | 24 | reached | reached |
| sealed | 10 | 46 | 24 | stopped | no_frontier |
| U | 0 | 32 | 0 | reached | reached |

<!-- end -->

## 选点时丢掉方向有什么影响

[T17 基线对照](runs/T17/baselines.csv)分别测固定帧和独立闭环。方向探针分母来自全知复核，禁止向西的坡道反例单列。全知参考不进入在线分母。均值会删除狭窄角域中的可行点，最大值在本组与直接选方向同样保留通道。T17 使用全宽单向坡，不能与 T16 的局部坡绕行直接比较。

<!-- metrics:comparison -->

| 方法 | 同帧通道 | 闭环到达 | 未到达场景与原因 |
|---|---|---|---|
| dense | 7/7 | 3/4 | C no_reachable_frontier |
| mean2d | 4/7 | 2/4 | B no_frontier、C no_frontier |
| max2d | 7/7 | 3/4 | C no_reachable_frontier |
| xytheta | 7/7 | 3/4 | C no_reachable_frontier |

<!-- end -->

## 哪些选择影响成功和图规模

[T18 单因素数据](runs/T18/ablation.csv)由[版本化配置](../configs/ablation_v1.json)生成。各行的站点、边和可行局部动作都是各次总和，风险列统计所选前沿缺少已知退路的次数。查询通过要求返回路径并经未加噪真值复核。保留全部候选补回了一次缺路，但增加了边数。关闭门户角色未改变通过总数。16 档仅在局部规划中插值，动作候选总数也随之扩大，无法证明全局路网精度提高。

<!-- metrics:factors -->

| 配置 | 路线通过 | 前缀通过 | 风险 | 站点 | 边 | 可行局部动作 |
|---|---|---|---|---|---|---|
| full | 11/12 | 12/12 | 0 | 471 | 1317 | 60 |
| no_split | 9/12 | 12/12 | 0 | 376 | 1139 | 60 |
| no_portal | 11/12 | 12/12 | 0 | 477 | 1317 | 60 |
| no_directed | 12/12 | 12/12 | 0 | 612 | 2275 | 60 |
| no_turnaround | 9/12 | 10/12 | 0 | 464 | 1214 | 60 |
| no_trap | 11/12 | 12/12 | 3 | 471 | 1317 | 60 |
| delta3 | 10/12 | 11/12 | 0 | 533 | 979 | 60 |
| delta8 | 10/12 | 7/12 | 0 | 358 | 940 | 60 |
| stretch115 | 11/12 | 12/12 | 0 | 478 | 1397 | 60 |
| stretch150 | 11/12 | 12/12 | 0 | 465 | 1255 | 60 |
| noise10 | 10/12 | 12/12 | 0 | 450 | 1220 | 60 |
| noise20 | 8/12 | 11/12 | 0 | 457 | 1173 | 60 |
| half_bin | 11/12 | 12/12 | 0 | 471 | 1317 | 126 |

<!-- end -->

## 从空图开始是否值得构图

[T19 逐趟原表](runs/T19/timing.csv)与[分项和查询分位数](../research/performance.md)按廊长、湾位置和种子配对。比较 T5 和 T16 格点加 T8，包含观测、维护、执行和审计。表中是稠密 CPU 除以稀疏 CPU 的配对中位数，大于 1 表示稀疏全程更快。30 m 远湾结果接近，不能据此推断精确临界长度。

<!-- metrics:timings -->

| 调头位置 | 30 m | 50 m | 100 m | 150 m | 200 m |
|---|---|---|---|---|---|
| 近湾 | 0.810 | 0.822 | 0.705 | 0.663 | 0.647 |
| 远湾 | 0.992 | 1.132 | 1.327 | 1.433 | 1.627 |

<!-- end -->

## 复现实例与版本

从仓库根目录执行 `python3 scripts/reproduce.py`，先复核历史证据，再构建、回归并复跑下列子集。单独执行时以下命令以单配置生成器为例。构建输出在 `build/offline`。

| 任务与基线版本 | 样本命令 | 完整实验条件 |
|---|---|---|
| T9 · `3a155e9` | `build/offline/mvp C build/sample-C` | [静态](runs/T9/SUMMARY.md) |
| T16 · `4db3d7d` | `python3 scripts/replay.py --scene D_free --seed 42 --steps 100 --output build/sample-D` | [有限观测](runs/T16/SUMMARY.md) |
| T17 · `b0163d7` | `python3 scripts/compare.py --quick` | [同帧与闭环](runs/T17/SUMMARY.md) |
| T18 · `82fa769` | `python3 scripts/ablate.py --quick` | [消融与扫描](runs/T18/SUMMARY.md) |
| T19 · `01fd892` | `python3 scripts/benchmark.py --exe build/offline/benchmark --quick` | [冷启动](runs/T19/SUMMARY.md) |

## 验证边界与扩展轨道

| 档位 | 结论或待办 |
|---|---|
| 已验证 | 上列固定合成输入的有限闭环、可执行动作、独立复核与计时。包含缺路、提前停止和没有优势的样本。 |
| 已实现未验证 | T12 修复与 T13 剪枝具备专项测试，尚未证明在 T16 在线动态格点闭环中的联合收益。未验证全局近似界、超过 95% 的压缩率、稳定低于 1.15 的费用比及持续实时频率。 |
| 未实现 | X1 尚无论文原文核验交付。X2 尚无正式 ROS 2 八方向适配与过期帧验收。X5 尚无全链路论文汇总。 |
| 外部条件不足 | X3 需要三维动力学与成对试验。仓外 AEDE 平地预实验未验证轮胎接触、打滑、坡地制动。X4 尚无符合任务卡的野外数据回放和压力测试证据。 |

以上为 T20 时点的证据范围，X1～X5 均未验收。后续进展查[当前状态](STATUS.md)及[扩展卡](../tasks/TASK_BREAKDOWN.md)。
