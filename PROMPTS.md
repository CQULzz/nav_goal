# 可复制的 AI 接力提示词

## 日常接力（每次发同一段）

> 请接力开发 https://github.com/CQULzz/nav_goal 。若本机没有仓库就克隆 main，已有则先检查本地改动和远端断点，安全同步。阅读 AGENTS.md、progress/STATUS.md、progress/HANDOFF.md、progress/DECISIONS.md、当前任务卡和 design/CONTRACTS.md。运行 python3 scripts/bootstrap.py，优先恢复当前任务未完成的工作。本轮只完成 Next task 指定的一项，直接修改仓内源码并增加可失败的专项测试，逐条核对验收 A/B，保存真实证据，通过 --finish 后提交并推送到该仓库 main，核对远端提交号。未通过时按协议保存断点，不勾选、不强推。用中文报告完成项、实测、局限、回执链接、提交号和下一项。

## 指定扩展（替换 X2）

> 请在 https://github.com/CQULzz/nav_goal 按 AGENTS.md 接手 X2。先检查前置回执和本机环境。仅完成这张卡，真实运行规定的外部验证，保留仓库独立离线构建能力。具备全部证据后按协议验收、提交并推送。缺少必要环境时保留断点并写清缺少的组件和复现命令，不以模拟数据代替实测。

## 只读复核（替换 T9）

> 请审查 https://github.com/CQULzz/nav_goal 的 T9。用干净目录克隆 main，按验收卡复跑快测和专项，逐条比对实现、反例和回执。列出可复现的问题、文件位置、实际值和建议。不要改源码、刷新进度或推送。

## 中断保存

> 请停止扩展范围，按 nav_goal 的 AGENTS.md 保存当前任务断点。保留已改代码、测试、失败输入和下一条命令，避免将未完成任务标为通过。按回归状态选择 main 或独立 wip 分支提交并推送，告诉我另一台电脑如何接手，核对远端提交号。

Windows 上 Python 可改用 `py -3`。所有示例都不需要粘贴令牌、私钥或上一轮聊天。
