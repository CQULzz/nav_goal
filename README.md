# nav_goal · 未知地形中的 XYθ 稀疏路网导航

一辆车在窄谷尽头发现前路被封，车头向北，原地无法转身。它能否保持车头朝北倒退到开阔处，再调头去另一个岔口？这个项目用八方向可通过性图研究**如何在一次未知环境导航中保留这种可执行的路线，以及为此构图是否值得**。

**窄谷 C 已能从空图自主脱困。** T20 之后的[修复与 CMU AEDE 复验](research/valley_c/README.md)显示，使用全周激光时，XYθ 倒车约 16 m，在湾内调头后前进 4 m 到达。移除调头湾时，车辆保持朝北倒车约 18 m 后停车。原 T17 和 T20 报告保留修复前的测量结果。

**复制这句话给 AI 即可接力**

> 请按 https://github.com/CQULzz/nav_goal 的 AGENTS.md 接力完成下一项，验收后推送。

[接力必读 AGENTS.md](AGENTS.md) · [当前进度](progress/STATUS.md) · [任务书](tasks/TASK_BREAKDOWN.md) · [算法设计](design/CONTRACTS.md)

[八项文献与创新边界](research/literature.md)逐页核对航向分层、方向代价、稀疏采样和在线导航，并对照窄谷、单向坡和退路选择的实验记录。

[ROS 2 八方向适配器](ros2/README.md)提供 Humble 独立包、消息定义和可运行的收发示例。每帧最多输出一段已复核的调试轨迹，默认关闭后向探测和原地转向。离线复现无需安装 ROS。

## 复现离线研究结果

[交付报告](progress/DELIVERY_REPORT.md)汇总了可达性、失败案例、单因素消融和[全任务计时](research/performance.md)。已克隆的仓库在根目录运行以下命令。完整复现会执行全套快速回归，再核对五类小样本，不需要 ROS、网络、显卡或实车。

```sh
python3 scripts/reproduce.py
git status --short
```

单独核对归档数据、结论表格和本地引用可用 `python3 scripts/reproduce.py --audit-only`。复现实验写入被忽略的 `build/` 下的临时目录，完成后删除该临时目录，工作区应保持干净。计时和内存不要求与归档机器相同。Linux 上可先用 `cmake -S . -B build/offline -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-g -O1"` 保留断言并加速回归，使用 `CTEST_PARALLEL_LEVEL=3 python3 scripts/reproduce.py` 并行执行快测。正式性能实验按[单独命令](progress/runs/T19/SUMMARY.md)串行运行。

## 在另一台电脑开工

```bash
git clone --branch main https://github.com/CQULzz/nav_goal.git
cd nav_goal
python3 scripts/bootstrap.py
```

脚本先打印下一张任务卡，再配置、编译和执行离线回归。仓内直接维护源码、测试、任务书和证据。没有子模块，不需原电脑目录、其他源码仓、ROS、模型权重、外部地图或聊天记录。脚本不联网，不安装软件，不操作远端。

| 操作 | 本机条件 |
|---|---|
| 看任务、编辑代码 | Git 克隆或下载源码。运行 `python3 scripts/bootstrap.py --status` 仅需 Python 3.9+ 标准库 |
| 离线构建与验收 | Python 3.9+、CMake/CTest 3.21+、C++17 编译器与配套构建工具 |
| 回传接力 | Git 提交身份、GitHub 读取和推送权限。在本机配置，勿写入仓库 |
| X 线 | 根据特定任务使用论文原文、ROS 2、仿真器或合法数据源 |

Ubuntu 22.04 可使用 `git python3 cmake build-essential`。Windows 可用 VS 2022 的 C++ 桌面工具和 CMake，Python 命令改为 `py -3`。macOS 可用 Command Line Tools、CMake 和 Python 3。若用 SSH 认证，克隆地址可换为 `git@github.com:CQULzz/nav_goal.git`。已有干净 main 执行 `git pull --ff-only origin main`，先保护本地未提交工作。

## 任务路线

| 里程碑 | 编号 | 验收时能看到什么 |
|---|---|---|
| 开发起点 | T0 | 可编译的航向模型、自动回归、接力检查 |
| 静态路网 | T1–T9 | 四张合成图、稠密基线、方向分裂、单向坡与倒车脱困轨迹 |
| 在线闭环 | T10–T16 | 有限观测融合、局部修复、前沿选择和遮挡后改道 |
| 实验交付 | T17–T20 | 同条件对照、消融、任务总成本与可复现报告 |
| 扩展验证 | X1–X5 | 文献查证、ROS 2、三维仿真、野外数据和论文证据 |

上表是规划，完成情况只看[验收进度](progress/STATUS.md)。T0 是项目起点，不能从它推断任何导航性能。

```mermaid
flowchart LR
  A[合成地图] --> B[M2 动作验证]
  C[M1 在线观测] --> B
  B --> D[M3 旋转分量与稀疏路网]
  B --> E[稠密规划对照]
  D --> F[M4 增量维护]
  F --> G[M5 目标与退路搜索]
  G --> H[局部动作回放]
  H --> C
  H --> I[任务级比较]
  E --> I
```

## 代码入口

源码入口为 [model.hpp](include/nav_goal/model.hpp) 和 [model.cpp](src/model.cpp)。新增 .cpp 源文件要加入 [CMakeLists.txt](CMakeLists.txt) 的 nav_goal 库。测试可参考 [T0_contract.cpp](tests/T0_contract.cpp) 和 [T0_relay.py](tests/T0_relay.py)。构建输出在 `build/offline/`，可删除本地构建缓存后重新配置。回执保存在 `progress/runs/`，请勿清理。

[课题需求摘编](tasks/ORIGINAL_TASK_SPEC.md) 记录研究问题与假设。[任务书](tasks/TASK_BREAKDOWN.md) 提供可执行验收条件。[设计](design/CONTRACTS.md) 给出地图坐标、算例和算法边界。[决策](progress/DECISIONS.md) 记录取舍。

## 静态回放

运行 `python3 scripts/bootstrap.py` 构建后，可以复现[六个场景的静态对照图](progress/runs/T9/mvp.svg)。

```sh
build/offline/mvp all build/static
python3 scripts/plot_mvp.py build/static build/static/mvp.svg
```

多配置生成器使用 `build/offline/Debug/mvp`。将 `all` 换为 `A`、`B`、`C`、`C_exit`、`C_no_bay` 或 `D` 可单独运行。输出目录内包括地形、节点、有向边、轨迹样本和查询统计。命令最后可指定 Halton 补点数，默认 64。完整地图仅用于这项静态实验。

## 有限观测闭环

构建后可运行 [T16 单任务回放](progress/runs/T16/SUMMARY.md)。每次从空图开始。程序逐帧观测、更新可达图、选择局部动作，再用运动学模型步进。

```sh
python3 scripts/replay.py --scene all --seed 42 --steps 100 --output build/replay
```

也可用 `--binary` 指定可执行文件。`all` 保留原 T16 六场景批次。单独选 `A` 开阔地、`B` 可绕行的单向坡、`U` 形陷阱或 `D_free` 自由选路。盲端 `D` 和封闭对照 `sealed` 的前十步固定向北，每步都检查可行性，随后自主决策。步数预算包括这十步。新增的 `--scene C` 和 `--scene C_no_bay` 需单独运行，两者均从第一个动作起自主决策。

输出包括汇总 `episodes.csv`、每个场景的逐步记录和最终观测格，以及 [episode.svg](progress/runs/T16/episode.svg)。运行全部场景时绘制 D，单跑时绘制所选场景。结果中 `reached` 表示位置及航向达标，`stopped` 表示提前停止，`budget` 表示步数耗尽。
