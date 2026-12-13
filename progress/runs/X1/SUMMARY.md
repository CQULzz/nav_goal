# X1 论文 · 文献真实性和创新边界核验

## 输入与复现命令

2026-12-13 核查，基线 [9e841fb](https://github.com/CQULzz/nav_goal/tree/9e841fb159428061f868b7e1d3f7b821558d599d)。T0 已验收。Linux、Python 3.10.12、CMake/CTest 3.22.1、G++ 11.4.0。输入为任务卡八个名称、[课题摘编](../../../tasks/ORIGINAL_TASK_SPEC.md)和[证据表](sources.csv)中列出的版本，文献核验无随机输入。

从仓库根目录运行以下命令。前两条分别执行文献核查和损坏样例，后续命令执行全量回归、专项和历史归档审计。

```sh
python3 scripts/literature.py
python3 tests/X1_literature.py -v
CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --verify
ctest --test-dir build/offline -C Debug -R '^X1_literature$' --output-on-failure
python3 scripts/reproduce.py --audit-only
```

复查原文时按表中 `pdf_url` 对应版本打开文档，以 PDF 阅读器的一基页码定位 `evidence_at` 和 `limit_at`。本次对能直接取得的七份文件用 `pdfinfo`、`pdftotext` 和 `sha256sum` 核对页数、图式与文件摘要。GBPlanner 通过作者公开稿的网页阅读器核对图文。代码快照取作者仓库或 OMPL 指定版本的提交。验收入口为 `CTEST_PARALLEL_LEVEL=3 python3 scripts/bootstrap.py --finish X1`。

## 验收 A 的期望与实测

要求逐项定位原文、分清原文结论与本仓假设，并比较转向、代价、运动学、单任务和在线更新。[核验报告](../../../research/literature.md)记录八项原文、40 个比较单元、49 处页码与章节或图式定位，以及每项一个可检验问题。前四项对应 SE(2) NavMesh、dRVG、DGT-Map 和地形接近角模型 SPARTA。采样以 ICRA 2013 的 SPARS2 和 ICRA 2003 的 Bridge Test 录用稿为准。在线方法以 FAR Planner v3 和 GBPlanner 第一代论文为准。

航向层间转向、指定目标下逐次合并观测、八方向地形代价和窄道候选采样均有先例。SPARS2 定理 3 的渐近结论还含加性项，文末列出有向边推广问题。T7 的局部准入倍率不能据此解释成全局路径界。单任务的收益取决于回溯条件。由 T19 三对种子复算，200 m 近湾与远湾的稠密对格点 CPU 耗时比中位数分别为 0.647 和 1.627。

本仓仍值得检验的是同位置可互达航向分组、换挡计价和已知调头退路的组合。T18 的完整组通过 11/12，按点只留一个分量通过 9/12，全收候选通过 12/12。三个结果限定于归档的固定观测查询。C 的三方法 14 步来自离线复跑，AEDE 只复验 XYθ。

## 验收 B 的期望与实测

期望唯一键、指定八项、PDF 版本和定位完整，损坏记录应失败。[专项](../../../tests/X1_literature.py)核对标题、条目和链接唯一性、页数、版本标识、提交链接、日期、五维表格以及从 CSV 重新生成的证据段。缺行、键重复、越界页、倒序页、空锚点、缺失假设以及报告跳页链接被改为第 0 页均可检出。主线基线 25/25。新增后 26/26，专项 1/1，Python 三个用例通过，上述复查命令退出码均为 0。首次只写测试时因核查模块尚未创建退出 1，补入模块与报告后通过。

## 局限与下一步

GBPlanner 的 PDF 直下载返回 HTTP 403，作者上传的八页原文可逐页查阅，表中保留稿件号和链接，文件摘要记为未取得。SE(2) NavMesh、dRVG、DGT-Map 的实现提交未核实。另有三份作者仓库快照和两处 OMPL 参考实现。所有代码链接仅供定位，实验对应版本仍待确认。离线测试核验记录和报告的一致性，论文语义由人工核读。

八项核查不足以支持首创、全局近似保证或实车收益。后续 X5 还依赖 X3、X4 的实测。扩展项按用户指定继续。
