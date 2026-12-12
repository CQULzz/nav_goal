# T2 M2 · 连续足迹与转向门控

## 输入与复现命令

基线 `4ee83ab`，Linux，Python 3.10.12，CMake/CTest 3.22.1，GNU C++ 11.4.0，C++17 Debug。车体采用[设计约定](../../../design/CONTRACTS.md)的默认参数（长 2.0 m、宽 1.2 m、几何中心参考点、最小转弯半径 2.5 m，默认关闭原地转向 `supports_pivot=false`），场景夹具使用固定种子 42 的 A、B、C、Probes，并构造只读叠加图（单格硬墙、未知格、低分格及无界负坐标图）验证边界反例。

默认配置 `FootprintConfig`：保守单边裕度 `margin_m = 0.02 m`，平移步长上限 `max_translation_step_m = 0.04 m`，转角步长上限 `max_rotation_step_rad = 0.03 rad`，车角综合步长上限 `max_corner_step_m = 0.04 m`（约束 $\Delta s + R|\Delta\theta| \le 0.04\text{ m}$，其中 $R=\tfrac{1}{2}\sqrt{2.0^2+1.2^2}\approx 1.1662\text{ m}$），总采样预算上限 `max_samples = 65536`，通行阈值 `pass_threshold = 0.35`（含），原地转向阈值 `pivot_threshold = 0.65`（含），`min_precision = 0`，`risk_kappa = 0`。

在仓库根目录复跑，输出留在构建目录，保留历史回执：

```sh
python3 scripts/bootstrap.py --verify
ctest --test-dir build/offline -C Debug -R '^T2_' --output-on-failure
./build/offline/T2_footprint > build/offline/sweeps.csv
cmp build/offline/sweeps.csv progress/runs/T2/sweeps.csv
```

加入 T2 后全套回归 4/4、专项 `T2_footprint` 1/1 通过，CSV 生成与比对均退出 0。验收命令为 `python3 scripts/bootstrap.py --finish T2`。见[自动回执](report.json)与 [33 行扫掠记录](sweeps.csv)。

## 验收 A 的期望与实测

| 验收项 | 期望 | 实测 |
|---|---|---|
| A 原地转向门控 | 开启底盘转向能力允许旋转，关闭时拒绝 | 在 A 中心 (15.1,15.1) 遍测全部 16 组相邻方向旋转（±45°）：`supports_pivot=true` 全部 `feasible`（每组 28 个采样、115 个受影响格）；`supports_pivot=false` 全部 `blocked` / `pivot_unsupported` |
| C 中心平移与横摆 | 窄道中心沿南北向平移可行，横摆或原地偏转碰墙 | (14.9,12.1)→(14.9,24.1) 北向直行（302 采样、497 格）及 (14.9,24.1)→(14.9,4.1) 北向倒退入湾（501 采样、777 格）均 `feasible`，受影响格严格落在列 71–77。同位置朝东横摆 `C_corridor_pose_sideways_E` 命中墙格 (69,87)；开启底盘转向在窄道中由北转向东北 `C_corridor_pivot_N_to_NE` 在 85.0° 首次碰左墙 (70,85) 报 `hard_obstacle`。在调头湾 (14.9,4.1) 180° 原地转向及三段组合轨迹（倒退出窄道→湾内转向 180°→南行）开转向通过、关转向在 (14.9,6.1) 报 `pivot_unsupported` |
| 两端无碰、仅中间车角擦障反例 | 必须拦截并定位首个失败位姿与障碍格 | ① 相邻转向反例 `CE_rot_0_to_45_corner_graze`：单墙格 (31,25) 位于 [6.2,6.4)×[5.0,5.2)，车心 (5.04,5.10) 在 0°、45°（且零裕度下连中点 22.5° 也）无碰撞，右前角在 ~31° 扫入墙格；`margin=0.02` 于 25.0°、`margin=0.00` 于 26.6667° 均截获 `hard_obstacle` (31,25)。② 平移侧擦反例 `CE_trans_corner_graze`：车心沿 y=5.1 距单墙格 (30,28) [6.0,6.2)×[5.6,5.8) 有 0.5 m，两端 (4.0,5.1) 与 (8.2,5.1) 均安全，平移至 x=5.0 处车角擦障被截获。③ 移动+转向反例 `CE_traj_move_turn_graze`：两端 (4.0,5.1,0°) 与 (8.0,6.5,45°) 均安全，中段于 (5.8605,5.7512,20.9302°) 截获单墙格 (33,33) |

## 验收 B 的期望与实测

- **0° 跨 315° 短弧与中间复核**：`shortest_yaw_delta(0, 7π/4) = -π/4`，`shortest_yaw_delta(7π/4, 0) = +π/4`。在长弧侧放墙 (25,31) 并将中心 1–6 档置零时，`Wrap_0_to_315_short_ok` 及 `0→7`、`7→0` 相邻转向与两端点轨迹均走 -45°/+45° 短弧通过；显式要求逆时针长弧 `Wrap_0_to_315_long_ccw_hit` 在 47.9348° 命中长弧墙 (25,31)。在短弧中段放墙 (31,25) 时，0° 与 315° 均安全，`Wrap_0_to_315_short_graze`（0→7 与 7→0 双向及轨迹形式）在 335.0° 截获中间车角碰墙。
- **区分诊断与优先级**：分别实测并区分 `hard_obstacle`（`blocked`）、`out_of_bounds`（`blocked`，含部分越界与 `DBL_MAX` 防整数溢出）、`unknown_terrain`（`unknown`，含车角扫入未知格及中心单航向零精度）、`traversability_too_low`（`blocked`，B 朝西 0.10 拒，Probes 0.35 含等通过）、`pivot_unsupported`（`blocked`）、`pivot_disallowed_by_terrain`（`blocked`，B 坡面无墙但地形禁转）、`pivot_score_too_low`（`blocked`，0.50 可站但低于 0.65 禁转，0.65 含等通过，含起终分值不对称 0.90→0.50）、`sample_limit_exceeded`（`timeout`）与 `invalid_input`（`invalid`，NaN/空轨迹/非相邻档/负裕度）。同位姿同时覆写未知格 (70,75)（先扫描）与硬墙 (80,78)（后扫描）时，验证 `hard_obstacle` 优先于 `unknown_terrain`；沿平移先遇未知再遇硬墙时按时间序先报 `unknown_terrain`。另验证负坐标无界图（T10 兼容）与 `risk_kappa > 0` 的风险折扣公式。
- **采样上限、保守裕度与离散非完备性**：实测 `Bound_margin_002_blocks` 与 `Bound_margin_000_passes`（车头距墙 0.01 m 时默认 0.02 m 裕度拦截、零裕度放行），以及 `Bound_coarse_4m_misses` 与 `Bound_default_004m_catches`（零裕度配合 4 m 粗步长仅检两端点从而漏检中段单格墙，默认 0.04 m 步长截获）。在线性插值前提下，默认满足 $\tfrac{1}{2}(\Delta s + R|\Delta\theta|)\le 0.02\text{ m}=\text{margin\_m}$，使真车体在任意插值时刻落入较近采样点的膨胀矩形包络内；但对非线性曲线弦差、零裕度配置、数值边界容差及离散航向分箱地形分，本模块**不宣称一般连续完备性**。
- **额外稳健性与变异核验**：以 `-O1 -fsanitize=address,undefined -fno-sanitize-recover=all` 编译运行 `T2_footprint` 退出 0，输出 CSV 与 Debug 逐字节一致。在构建目录临时副本中分别注入 8 类错误（去掉 `supports_pivot` 门控、纯转向仅检两端、平移仅检两端、短弧改走长弧、去掉 OBB 车体轴 SAT 仅留 AABB、取消硬障碍优先、忽略保守裕度、用 0.35 替代 0.65 转向阈值），8/8 均使 `T2_footprint` 退出 1。

## 局限与下一步

[footprint.hpp](../../../include/nav_goal/footprint.hpp) 仅校验静态几何包络、中心格八向可通过性与原地转向门控，不检验非完整曲率半径、前后挡位切换、B 场景单向西移限制（`forbid_westward`）或路径代价比。碰撞包络与中心格地形分按设计约定分离，未对全车角逐格复查方向分。对任意轨迹采样的段间采用线性位姿与短弧航向插值，非连续解析扫掠。下一项 T3 在 T2 之上实现直线、圆弧、倒车、原地转向运动基元、换挡惩罚与有向代价。
