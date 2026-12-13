"""T19 paired cold starts. One child per mission, no planning in the reporter."""
import argparse
import csv
import math
import platform
import statistics
import subprocess
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

SIZES = (30, 50, 100, 150, 200)
SEEDS = (42, 43, 44)
PLANNERS = ("sparse", "dense")
LIMITS = ("10000", "500", "60000")  # expansions per query, steps, wall ms
PHASES = ("sensing", "build", "maintain", "query", "local", "audit")


def schedule(quick):
    serial = 0
    for length in SIZES[:1] if quick else SIZES:
        for difficulty in ("near", "far"):
            for seed in SEEDS[:1] if quick else SEEDS:
                for planner in PLANNERS[::(-1 if serial % 2 else 1)]:
                    yield (str(length), difficulty, str(seed), planner)
                serial += 1


def machine():
    cpu = platform.processor() or "unknown"
    proc = Path("/proc/cpuinfo")
    if proc.is_file():
        cpu = next((line.partition(":")[2].strip() for line in
                    proc.read_text(errors="replace").splitlines() if line.startswith("model name")), cpu)
    return f"{platform.system()} {platform.release()}, {platform.machine()}, {cpu}"


def samples(row):
    return [float(x) for x in row["query_samples_us"].split("|") if x]


def percentile(points, percent):
    if not points:
        return "na"
    return format(sorted(points)[math.ceil(len(points) * percent / 100) - 1], ".6f")


def run(exe, quick):
    host = machine()
    rows = []
    for index, args in enumerate(schedule(quick)):
        start = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        output = subprocess.check_output([str(exe.resolve()), *args, *LIMITS], text=True)
        row, = csv.DictReader(output.splitlines())
        row.update(machine=host, order=str(index + 1), started_utc=start)
        for p in (50, 95):
            row[f"query_p{p}_us"] = percentile(samples(row), p)
        rows.append(row)
    return rows


def require(ok, message):
    if not ok:
        raise ValueError(message)


def validate(rows, quick=False):
    schedule_rows = list(schedule(quick))
    require(len(rows) == len(schedule_rows), "incomplete benchmark")
    for field in ("machine", "compiler", "build_type"):
        require(len({r[field] for r in rows}) == 1, f"mixed {field}")
    for i, (r, expected) in enumerate(zip(rows, schedule_rows), 1):
        require(datetime.fromisoformat(r["started_utc"]).tzinfo is not None, "missing clock reference")
        key = tuple(r[k] for k in ("size_m", "difficulty", "seed", "planner"))
        require(key == expected and int(r["order"]) == i, "unpaired seed or wrong order")
        require(tuple(r[k] for k in ("expansion_limit", "step_limit", "wall_limit_ms")) == LIMITS,
                "budget changed")
        shift = 2 * (int(r["seed"]) % 3)
        bay = int(r["size_m"]) - 9.9 - shift if r["difficulty"] == "near" else 6.1 + shift
        require(abs(float(r["bay_x_m"]) - bay) < 1e-6, "wrong pocket position")
        require(r["peak_rss_kib"] == "na" or int(r["peak_rss_kib"]) > 0, "invalid peak RSS")
        if i % 2 == 0:
            require(r["bay_x_m"] == rows[i - 2]["bay_x_m"], "unpaired bay")
        points = samples(r)
        require(len(points) == int(r["queries"]) and all(x >= 0 and math.isfinite(x) for x in points),
                "invalid latency samples")
        require(int(r["replans"]) == max(0, len(points) - 1) and
                0 <= int(r["blocked_replans"]) <= int(r["replans"]), "bad replan count")
        require(abs(sum(points) - float(r["query_wall_us"])) < .01, "query time mismatch")
        for p in (50, 95):
            require(r[f"query_p{p}_us"] == percentile(points, p), "wrong percentile")
        for clock in ("cpu_us", "wall_us"):
            parts = [float(r[f"{phase}_{clock}"]) for phase in PHASES]
            total = float(r["total_" + clock])
            require(math.isfinite(total) and all(x >= 0 for x in parts)
                    and sum(parts) <= total + .01, "overlapping or invalid times")
        if r["planner"] == "dense":
            require(all(float(r[k]) == 0 for k in ("build_cpu_us", "build_wall_us",
                    "maintain_cpu_us", "maintain_wall_us")), "unexpected dense cache")
        require(r["state"] in ("reached", "failed", "timeout") and r["reason"], "missing outcome")
        require((r["state"] == "reached") == (r["reason"] == "reached"), "inconsistent outcome")
        require((r["state"] == "timeout") ==
                (r["reason"] in ("wall_limit", "expansion_limit", "sample_limit")), "timeout mislabeled")
        require(math.isfinite(float(r["cost"])) and float(r["cost"]) >= 0, "invalid travel cost")
        require(int(r["expanded"]) <= int(r["expansion_limit"]) * int(r["queries"]),
                "expansion budget exceeded")
        require(0 <= int(r["steps"]) <= int(r["step_limit"]), "step limit exceeded")
        require(0 <= float(r["retreat_m"]) <= float(r["reverse_m"]) <= float(r["sim_m"]),
                "inconsistent distances")
        require(abs(float(r["sim_s"]) - float(r["sim_m"]) - int(r["pivots"])) < 1e-5,
                "simulated time mismatch")
        if r["state"] == "reached":
            require(len(points) > 0 and int(r["pivots"]) >= 4 and float(r["retreat_m"]) > 0,
                    "missing reversal or turn")
            require(abs(float(r["sim_m"]) - 2 * float(r["retreat_m"]) - int(r["size_m"]) + 6)
                    < 1e-5, "wrong net displacement")


def table_row(group):
    def avg(k):
        return statistics.mean(float(r[k]) for r in group)

    def ms(k):
        return format(avg(k) / 1000, ".2f")

    latencies = [v for r in group for v in samples(r)]
    percentiles = [str(round(float(percentile(latencies, p)), 1)) if latencies else "缺"
                   for p in (50, 95)]
    rss = [int(r["peak_rss_kib"]) for r in group if r["peak_rss_kib"] != "na"]
    peak = str(max(rss)) if len(rss) == len(group) else "缺"
    counts = Counter(r["state"] for r in group)
    state = "/".join(str(counts[k]) for k in ("reached", "failed", "timeout"))
    rate = counts["reached"] / len(group)
    return (f"{rate:.1%} | {state} | {ms('total_cpu_us')} | {ms('total_wall_us')} | "
            f"{avg('sim_m'):.1f} | {avg('retreat_m'):.1f} | {avg('replans'):.1f} | "
            f"{'/'.join(percentiles)} | {peak}")


def report(rows, quick=False):
    """Regenerate both summary tables from the unfiltered evidence."""
    validate(rows, quick)
    first = rows[0]
    limits = ", ".join(sorted(set(r["seed"] for r in rows)))
    lines = [
        "# T19 单任务成本" + ("（快测子集）" if quick else ""),
        "",
        f"测试环境为 {first['machine']}，{first['compiler']} {first['build_type']}。"
        f"种子为 {limits}。执行 {len(rows)} 次，"
        f"其中 {sum(r['state'] == 'reached' for r in rows)} 次到达。每个进程只执行一次任务。",
        "",
        "## 同种子比较",
        "",
        "按同一长度、调头湾位置和种子配对。只在双方到达且测得正时间时计算"
        "稠密除以稀疏的全程耗时比，表中取配对比值中位数。超过 1 表示本组稀疏更快。"
        "同时列出稀疏全程 CPU 更低的对数。小样本的交叉仅限于实测点，不能外推临界值。",
        "",
        "| 廊长 m | 湾 | 有效配对 | CPU 比 | 墙钟比 | 稀疏 CPU 胜 |",
        "|---:|---|---:|---:|---:|---:|",
    ]
    summary = [
        "## 分组明细",
        "",
        "到达、失败、超时按次数列出。CPU 和墙钟为每次完整任务均值，包含失败。"
        "行程、回退和重规划为同组均值。汇总组内所有查询按最近秩取 P50 和 P95。"
        "RSS 为各子进程高水位的最大值，Linux 取当前进程 /proc/self/status 中的 VmHWM，读取失败或在其余平台记缺失。",
        "",
        "| 廊长 m | 湾 | 方法 | 成功率 | 到达/失败/超时 | CPU ms | 墙钟 ms | 行程 m | 回退 m | 重规划 | P50/P95 µs | 峰值 KiB |",
        "|---:|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    clock_fields = ("total_cpu_us", "total_wall_us")
    ranges = {"稀疏 CPU 更低": [], "稠密 CPU 更低": [], "持平或无有效配对": []}
    for size, difficulty in dict.fromkeys((r["size_m"], r["difficulty"]) for r in rows):
        case = [r for r in rows if r["size_m"] == size and r["difficulty"] == difficulty]
        groups = [{r["seed"]: r for r in case if r["planner"] == method} for method in PLANNERS]
        sparse, dense = groups
        paired = [(s, dense[seed]) for seed, s in sparse.items()
                  if s["state"] == dense[seed]["state"] == "reached"
                  and all(float(r[k]) > 0 for k in clock_fields for r in (s, dense[seed]))]
        ratios = [statistics.median(float(d[k]) / float(s[k]) for s, d in paired)
                  for k in clock_fields] if paired else []
        speed = " | ".join(format(x, ".3f") for x in ratios) if paired else "缺 | 缺"
        wins = sum(float(s["total_cpu_us"]) < float(d["total_cpu_us"]) for s, d in paired)
        label = "近" if difficulty == "near" else "远"
        name = "稀疏 CPU 更低" if ratios and ratios[0] > 1 else (
            "稠密 CPU 更低" if ratios and ratios[0] < 1 else "持平或无有效配对")
        ranges[name].append(f"{size} m {label}湾")
        lines.append(f"| {size} | {label} | {len(paired)}/{len(sparse)} | {speed} | {wins} |")
        for method, group in zip(("稀疏", "稠密"), groups):
            summary.append(f"| {size} | {label} | {method} | {table_row(list(group.values()))} |")
    for name, cases in ranges.items():
        if cases:
            lines.extend(["", f"{name}的组别为 {'、'.join(cases)}。"])
    if not ranges["稀疏 CPU 更低"] or not ranges["稠密 CPU 更低"]:
        lines.extend(["", "本批未观察到全程 CPU 优势反转。"])
    failures = Counter(r["reason"] for r in rows if r["state"] != "reached")
    reasons = "、".join(f"{k} {v} 次" for k, v in sorted(failures.items()))
    summary.extend(["", (f"失败和超时包括{reasons}。" if reasons else "没有失败或超时。"),
                    f"受阻触发的重规划共 {sum(int(r['blocked_replans']) for r in rows)} 次。"])
    phases = [
        "## 单次任务分项均值（毫秒）",
        "",
        "| 方法 | 计时 | 观测融合 | 初建 | 维护 | 查询 | 局部 | 真值审计 | 其他 | 总计 |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for method in PLANNERS:
        group = [r for r in rows if r["planner"] == method]
        for clock in ("cpu", "wall"):
            parts = [statistics.mean(float(r[f"{k}_{clock}_us"]) for r in group) / 1000
                     for k in (*PHASES, "total")]
            parts.insert(-1, parts[-1] - sum(parts[:-1]))
            cells = " | ".join(format(x, ".3f") for x in parts)
            phases.append(f"| {method} | {clock} | {cells} |")
    result = "\n".join(lines + [""] + summary + [""] + phases) + "\n" + METHOD
    return result if quick else result + "\n[完整实验原始表](../progress/runs/T19/timing.csv)\n"


METHOD = """
## 计时边界和复现

- 以 0.2 m 格制作 1.8 m 宽的窄廊（世界系 x 东 y 北，单位 m），廊内只有东西向可行，唯一的 3.4 m 宽调头湾可原地转向。
  起点 (2.1, 4.1) 朝东，目标 (廊长−3.9, 4.1) 朝西。设 k 为种子模 3，
  近湾横坐标为廊长−9.9−2k，远湾为 6.1+2k。种子也改变每列的地形分数。
  回退仅统计向西的位移，车头调至朝西后倒车向东也计入倒车里程。
- 传感范围 5.3 m、全向，真值仅供 T11 观测和独立加密复核。每次从空图开始，
  终姿足迹未被证实时先查朝目标的 2 m 子目标，终姿可站后查询完整任务。每步执行 T15 的
  一个局部动作，余程耗尽或已走 8 步时重查。局部受阻则原地重查一次。
  重规划次数为首查后全部查询数。平移按 1 m/s、原地转向按 π/4 rad/s 计算模拟时间。
- 统一车体 2×1.2 m、格距 2 m、轴向前进或倒车、45° 转向和 T3 代价。
  稀疏方法使用 T16 观测格点图和 T8 精确接点搜索，稠密方法使用 T5 状态晶格 A*。
  这个窄廊实验隔离了已验证动作的复用成本，不直接评价 T7 采样、T13 剪枝或 T14 通用前沿选择。
- 每次查询限制 10000 次展开，每个任务限制 500 次动作，墙钟软限 60 秒，在动作边界和结束时检查。
  展开或采样预算耗尽记超时，步数耗尽记失败。每对交替先后次序，同一二进制串行启动，
  不预热、不跨任务复用地图、图和路径。操作系统页缓存、调频和调度噪声未控制。
- 单线程 CPU 与单调墙钟分别计时，均从空图初始化前至整次任务结束，排除进程启动、
  合成世界初始化及结果输出。建图为首次格点图更新，维护含以后新增与重检，稠密方法二者为零。
  查询含子目标判定、搜索和路径重放，局部含动作复核、步进和访问标记。审计与各阶段串行且互斥，
  总计直接测量，其他为总计减分项，包括对象销毁与计时开销。模拟行驶时间不计入 CPU 或墙钟。
- 在仓库根目录执行以下命令。原始 CSV 每行是一趟任务，started_utc 记录启动时刻。
  query_samples_us 按出现顺序记录逐次查询的墙钟微秒值。
  加 --quick 仅运行 30 m 两种难度各一对。正式实验单独运行，避免与编译或其他负载重叠。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --target benchmark
python3 scripts/benchmark.py --exe build/benchmark --output build/timing.csv --report build/performance.md
```
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, default=Path("build/benchmark"))
    parser.add_argument("--output", type=Path, default=Path("build/timing.csv"))
    parser.add_argument("--report", type=Path)
    parser.add_argument("--quick", action="store_true")
    args = parser.parse_args()
    rows = run(args.exe, args.quick)
    validate(rows, args.quick)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    if args.report:
        args.report.parent.mkdir(exist_ok=True, parents=True)
        args.report.write_text(report(rows, args.quick), encoding="utf-8")
    print(f"{len(rows)} missions saved to {args.output}")


if __name__ == "__main__":
    main()
