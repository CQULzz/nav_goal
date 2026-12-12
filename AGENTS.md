# nav_goal 接力协议

本仓是任务、代码和证据的唯一项目仓。默认一个 Agent 一次做一张卡，按编号串行接力。工作对象为 CQULzz/nav_goal。不要从参考项目导入环境限制、实车参数或未核实的结论。

## 1. 接手

1. 新机器克隆 `https://github.com/CQULzz/nav_goal.git` 的 main。已有仓库先执行 `git status -sb`、`git remote -v` 和 `git log -3 --oneline`。保护本地改动，在干净的 main 上 `git pull --ff-only origin main`。确认目标远端属于 CQULzz/nav_goal。
2. 阅读 [进度](progress/STATUS.md)、[断点](progress/HANDOFF.md)、[决策](progress/DECISIONS.md)、[任务书](tasks/TASK_BREAKDOWN.md) 中当前卡和 [设计](design/CONTRACTS.md)。初次接手再读[需求](tasks/ORIGINAL_TASK_SPEC.md)。检查 `git branch -r --list 'origin/wip/*'` 和已有回执草稿；若当前项有未合入断点，先比较关联记录和提交，续做已有工作。
3. 运行 `python3 scripts/bootstrap.py`。Windows 使用 `py -3`。只读查看可加 `--status`。基线失败先复现并定位，在断点写清原因。禁止仅凭文档判断已有代码通过。不要自动安装其他仓库或依赖本机绝对路径。
4. 默认选打印的 Next task。只有明确指定 X 项且前置齐备才做扩展。运行 `python3 scripts/bootstrap.py --start T1`（替换编号）生成草稿，重复调用保留已有内容。草稿没有远端锁功能。同一任务不要在多台机器同时推进。并行工作使用独立分支并指定集成人。

## 2. 实现与验收

- 先列出本卡 A、B 验收反例，写能失败的测试，再实现代码。主线只依赖仓内代码与标准开发工具。测试文件为卡片指定名称，例如 `tests/T1_scenes.cpp` 或 `tests/T1_scenes.py`，同名二选一。CTest 在构建目录执行，定位夹具时禁止依赖启动目录。单个快测默认 120 秒，长实验另列命令与数据。
- 运行 `python3 scripts/bootstrap.py --verify`，再执行卡片要求的专项实验。保留失败案例与修正结果。不要弱化既有断言、硬编码预期轨迹、把真值传给在线规划器或用假数据填实测。默认离线运行，普通回归不启动外部仿真、硬件或发送运动命令。
- 填写 `progress/runs/T1/SUMMARY.md` 四节，写明输入、版本/种子、可复制命令、退出码、A/B 期望与实测、限制和下一步。生成卡片指定的非空证据文件及正文要求的附件。包含表头、单位与失败行。实测证据用相对路径，不提交隐私、令牌、缓存、模型或原始大包。设计变动追加至 DECISIONS.md，明确提案和已验证结论。
- 逐条人工核对通过后执行 `python3 scripts/bootstrap.py --finish T1`。脚本检查顺序、前置、摘要结构、主证据、专项测试及全套快测，生成 report.json 和 STATUS.md。脚本不能判断实验真实性和论文结论。缺证据、跳过、超时或失败不得标完。禁止直接编辑进度、伪造回执或改旧证据；勘误用新记录引用旧记录。
- `--finish` 后复看即将提交的文件。STATUS.md 由卡片和回执生成。若交接中断导致回执与进度不同步，先核对 Git 差异和已提交版本，保留故障记录，修复一致性后重测。禁止为跳过卡片而改编号、前置或检查脚本。

## 3. 交接与中断

**本卡通过。** 清除 HANDOFF.md 中已解决的活动断点，保留有价值的失败说明在回执或决策中。在用户已授权推送时，仅暂存本卡相关文件，检查回执和源码都在暂存区。例如 T1 可执行以下命令，按实际改动调整路径。

```bash
git status -sb
git add -- CMakeLists.txt include/nav_goal/scenes.hpp src/scenes.cpp tests/T1_scenes.cpp progress/runs/T1 progress/STATUS.md
git diff --cached --stat
git diff --cached --check
git commit -m "T1: 完成合成地形与查询验证"
git push origin main
git rev-parse HEAD
git ls-remote origin refs/heads/main
```

有断点、决策或其他文件时一并按路径暂存。确认本地 HEAD 与远端 main 一致后再报告完成。远端前进时先取回并核对同卡有无重复，整合后重跑；不得强推、重置或覆盖他人改动。无推送权限时说明本地提交号与未同步状态。

**做到一半。** 不运行 `--finish`，不打勾。在 HANDOFF.md 写任务号、已改路径、已通过与失败的检查、触发输入、剩余工作和下一条命令。回归全绿但尚缺专项实验，可提交带 `WIP T1` 的进度和代码至 main。若工作尚不能构建，使用 `wip/T1-简短标识` 分支提交并推送，保持 main 健康。在分支的 HANDOFF.md 写恢复方法，告知用户分支名。接手者检查远端 wip 分支和 main 的差异，先恢复相应分支，验收通过才整合至 main。

最终用中文汇报任务号、实测与未测、回执路径、提交号、远端状态和下一项。完成一张卡后停止，除非本轮用户要求继续。
