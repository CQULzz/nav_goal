# T0 协作底座与航向契约

## 输入与复现命令

Linux，Python 3.10.12，CMake/CTest 3.22.1，GNU C++ 11.4.0，C++17 Debug。仅使用本仓源码和标准库，无外部地形、权重或 ROS。运行 `python3 scripts/bootstrap.py`。单项命令为 `./build/offline/T0_contract`、`python3 tests/T0_relay.py`。首轮收尾使用 `python3 scripts/bootstrap.py --finish T0`，已收尾后用 `--verify` 复跑。详见 [输出](contract.txt) 与 [回执](report.json)。

## 验收 A 的期望与实测

逐档验证前进车头不变、倒车位移相差 4 档、八向精度初始化为零、原地转向无位移方向、非有限航向被拒。首跑在 −22.5° 的取整边界失败（CTest 退出 8）。为归一化后的临界值加入机器精度容差，并补测 8 个中点及其两侧 1e-8 rad。复测符合向增大的航向档舍入的约定，退出 0。

## 验收 B 的期望与实测

全套 CTest 两个目标通过，退出 0。另在含空格的新路径从源码构建成功。接力测试涵盖下一项推导、禁止跳号及缺前置、缺少精确专项名、空或跳过测试、未填草稿、缺实测行和证据变造。7 项 Python 测试均通过。手动尝试提前验收 T1 和缺少 contract.txt 时收尾 T0 均被拒绝。普通回归不生成完成记录。

## 局限与下一步

只验收工程起点，未实现地形生成、规划、闭环或论文实验。Windows 和 macOS 尚未实机复测。下一项 T1 按 [四类地形约定](../../../design/CONTRACTS.md) 编写场景与测试，运行 `python3 scripts/bootstrap.py --start T1` 创建草稿。
