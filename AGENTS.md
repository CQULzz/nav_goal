# nav_goal · AI 接力必读

> 请按 https://github.com/CQULzz/nav_goal 的 AGENTS.md 接力完成下一项，验收后推送。

收到这句话就直接动手。默认每次完成一项，优先续做断点。任务编号从仓库读取，无需用户提供上轮聊天或手动指定编号。

## 1. 接手

- 新机克隆 `git clone --branch main https://github.com/CQULzz/nav_goal.git` 并进入仓库。已有仓库先用 `git status -sb`、`git remote -v` 检查现场。保护未提交工作，确认 origin 指向 CQULzz/nav_goal，在干净的 main 上执行 `git pull --ff-only origin main`。
- 检查[进度](progress/STATUS.md)、[断点](progress/HANDOFF.md)、[决策](progress/DECISIONS.md)和 `git branch -r --list 'origin/wip/*'`。对照当前任务的分支、草稿和 main，保留已有工作，避免重复开发。
- 运行 `python3 scripts/bootstrap.py`，按输出的 **Next task** 和[设计约定](design/CONTRACTS.md)开工。脚本显示[任务书](tasks/TASK_BREAKDOWN.md)中当前卡的全文并跑基线。首次接手可查[课题需求](tasks/ORIGINAL_TASK_SPEC.md)。基线失败先定位并记录。
- 离线主线只用本仓、Python 3.9+ 标准库、CMake/CTest 3.21+ 和 C++17 工具链。Windows 用 `py -3`。仅查看任务可加 `--status`。

## 2. 开发与验收

下表用 T1 举例，实际执行时替换为当前编号。

| 步骤 | 操作 |
|---|---|
| 开始 | `python3 scripts/bootstrap.py --start T1` 创建或保留回执草稿。 |
| 开发 | 按卡片 A/B 写能暴露错误的专项测试，直接修改仓内源码。测试放在 `tests/`，使用卡片指定名称和 .cpp 或 .py 后缀。 |
| 验证 | `python3 scripts/bootstrap.py --verify` 跑全部快测，再执行卡片要求的专项实验。 |
| 留证 | 在 `progress/runs/T1/` 提交指定证据及附件。填全 SUMMARY.md 的输入、版本或种子、复现命令、退出码、期望与实测、失败案例和局限。设计变化追加至 DECISIONS.md。 |
| 验收 | 逐条核对通过后执行 `python3 scripts/bootstrap.py --finish T1` 生成 report.json 和 STATUS.md。清除已解决的活动断点。 |

禁止跳号、弱化断言、写死规划答案、向在线规划器泄漏真值、伪造实测或手改进度与历史回执。普通回归不启动外部仿真或硬件。扩展 X 任务仅在用户指定且前置满足时执行，缺少真实验证条件时记录断点。

## 3. 提交或保存断点

- **已通过**。仅暂存本项相关源码、测试、进度和证据，排除凭据、构建缓存与大包。用 `git diff --cached --stat` 和 `git diff --cached --check` 检查后提交，按接力请求执行 `git push origin main`。
- **未通过或中断**。不执行 `--finish`。在 HANDOFF.md 写明任务、分支、已改文件、失败输入、剩余工作和下一条命令。若回归通过但还缺实验，可提交 WIP 到 main。构建或回归失败时将断点与代码保存到独立的 `wip/任务号-简短标识` 分支，按推送授权同步该分支。
- **核对**。用 `git rev-parse HEAD` 与 `git ls-remote origin refs/heads/main` 比对提交号，断点分支换成对应分支名。远端有新提交时先检查重复工作，整合后重测。不得强推或覆盖他人修改。不能推送时明确说明未同步。
- **简报**。用中文简短报告任务号、实测与未测、回执链接、远端提交号或断点分支、下一项。完成一项即停。

用户明确要求只读复核时，在干净副本复跑指定卡，报告差异，不改进度、不提交、不推送。只要求保存断点时直接执行第 3 节的中断流程。
