"""Recompute the offline research tables and check the source links."""
import csv
import json
import re
import statistics
from urllib.parse import unquote

import ablate
import benchmark
import bootstrap
import compare

ROOT = bootstrap.ROOT
RUNS = bootstrap.RUNS
REPORT = ROOT / "progress/DELIVERY_REPORT.md"
PERFORMANCE = ROOT / "research/performance.md"
REAL_FIELDS = {
    "sparse_cost", "dense_cost", "cost", "forward_m", "reverse_m", "plan_cost", "truth_cost",
    "selected_score", "local_score", "goal_yaw", "start_yaw", "time_s", "x", "y", "yaw",
    "end_x", "end_y", "end_yaw", "turn", "wall_m", "length", "frontier_x", "frontier_y",
}


def read(path):
    with path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows or any(None in r or None in r.values() for r in rows):
        raise ValueError(f"empty or incomplete table {path}")
    return rows


def table(name):
    return read(RUNS / name)


def config():
    return json.loads(ablate.CONFIG.read_text(encoding="utf-8"))


def links(path, text):
    for url in re.findall(r"\]\(([^)\s]+)\)", text):
        if url.startswith(("https://", "http://", "#")):
            continue
        target = (path.parent / unquote(url.split("#")[0])).resolve()
        if not target.is_relative_to(ROOT) or not target.exists():
            raise ValueError(f"missing or non-local link in {path.name}: {url}")


def comparison(rows):
    compare.validate(rows)
    lines = []
    for policy in ("dense", "mean2d", "max2d", "xytheta"):
        frame = [r for r in rows if r["policy"] == policy and r["mode"] == "frame"]
        loop = [r for r in rows if r["policy"] == policy and r["mode"] == "loop"]
        channels = sum(int(r["kept"]) for r in frame)
        required = sum(int(r["required"]) for r in frame)
        failures = "、".join(r["scene"] + " " + r["reason"] for r in loop if r["state"] != "reached")
        ok = sum(r["state"] == "reached" for r in loop)
        lines.append(f"| {policy} | {channels}/{required} | {ok}/{len(loop)} | {failures or '无'} |")
    return "\n".join(lines)


def factors(rows):
    ablate.validate(rows)
    ablate.check_design(rows, config())
    lines = []
    for variant in ablate.variants(config()):
        group = [r for r in rows if r["variant"] == variant]
        numbers = [sum(int(r[k]) for r in group) for k in
                   ("route_ok", "frontier_ok", "selected_risky", "hubs", "edges", "local_feasible")]
        lines.append(f"| {variant} | {numbers[0]}/{len(group)} | {numbers[1]}/{len(group)} | "
                     f"{numbers[2]} | {numbers[3]} | {numbers[4]} | {numbers[5]} |")
    return "\n".join(lines)


def timings(rows):
    if PERFORMANCE.read_text(encoding="utf-8") != benchmark.report(rows):
        raise ValueError("performance.md differs from recomputed timing table")
    lines = []
    for difficulty in ("near", "far"):
        cells = []
        for size in benchmark.SIZES:
            pairs = [(s, d) for s, d in zip(rows[::2], rows[1::2])
                     if s["difficulty"] == difficulty and s["size_m"] == str(size)]
            ratios = []
            for first, second in pairs:
                sparse, dense = sorted((first, second), key=lambda r: r["planner"] != "sparse")
                if any(r["state"] != "reached" or float(r["total_cpu_us"]) <= 0 or
                       float(r["total_wall_us"]) <= 0 for r in (sparse, dense)):
                    continue
                ratios.append(float(dense["total_cpu_us"]) / float(sparse["total_cpu_us"]))
            cells.append(f"{statistics.median(ratios):.3f}" if ratios else "无有效配对")
        lines.append("| " + ("近湾" if difficulty == "near" else "远湾") + " | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def static():
    rows = table("T9/mvp.csv") + table("T9/D512.csv")
    keys = [(r["scene"], r["halton_samples"]) for r in rows]
    if keys != [(s, "64") for s in ("A", "B", "C", "C_exit", "C_no_bay", "D")] + [("D", "512")]:
        raise ValueError("static reference changed")
    lines = []
    for r in rows:
        def price(name):
            if r[name] != "feasible":
                if r[name + "_cost"] != "na":
                    raise ValueError("failed static route has a cost")
                return r[name + "_reason"]
            return format(float(r[name + "_cost"]), ".3f")
        valid = r["sparse"] == r["dense"] == "feasible" and float(r["dense_cost"]) > 0
        ratio = format(float(r["sparse_cost"]) / float(r["dense_cost"]), ".3f") if valid else "—"
        lines.append(f"| {r['scene']} | {r['halton_samples']} | {price('sparse')} | "
                     f"{price('dense')} | {ratio} |")
    return "\n".join(lines)


def online():
    lines = []
    for r in table("T16/episodes.csv"):
        if int(r["truth_violations"]) or int(r["known_violations"]):
            raise ValueError("invalid T16 replay")
        lines.append(f"| {r['scene']} | {r['forced_steps']} | {r['steps']} | "
                     f"{float(r['reverse_m']):g} | {r['state']} | {r['reason']} |")
    return "\n".join(lines)


def sections():
    return {
        "static": ("场景 | 补点数 | 稀疏费用 | 稠密费用 | 费用比", static()),
        "online": ("场景 | 指定步 | 动作总数 | 倒车 m | 终态 | 原因", online()),
        "comparison": ("方法 | 同帧通道 | 闭环到达 | 未到达场景与原因",
                       comparison(table("T17/baselines.csv"))),
        "factors": ("配置 | 路线通过 | 前缀通过 | 风险 | 站点 | 边 | 可行局部动作",
                    factors(table("T18/ablation.csv"))),
        "timings": ("调头位置 | " + " | ".join(f"{size} m" for size in benchmark.SIZES),
                    timings(table("T19/timing.csv"))),
    }


def render(text):
    for key, (header, rows) in sections().items():
        begin, end = "<!-- metrics:" + key + " -->", "<!-- end -->"
        if text.count(begin) != 1:
            raise ValueError(f"missing or repeated evidence block {key}")
        before, remaining = text.split(begin)
        _, marker, after = remaining.partition(end)
        if not marker:
            raise ValueError(f"missing table end {key}")
        separator = "|---" * (header.count("|") + 1) + "|"
        text = before + f"{begin}\n\n| {header} |\n{separator}\n{rows}\n\n{end}" + after
    return text


def audit():
    cards = bootstrap.parse_cards((ROOT / "tasks/TASK_BREAKDOWN.md").read_text(encoding="utf-8"))
    done = bootstrap.completed(cards, RUNS)
    if not {f"T{i}" for i in range(20)}.issubset(done):
        raise ValueError("missing prerequisite receipt")
    if bootstrap.STATUS.read_text(encoding="utf-8") != bootstrap.status_text(cards, done):
        raise ValueError("stale status")
    text = REPORT.read_text(encoding="utf-8")
    if render(text) != text:
        raise ValueError("research table differs from raw data")
    for doc in (REPORT, ROOT / "README.md", PERFORMANCE, RUNS / "T20/audit.md",
                *(RUNS / task / "SUMMARY.md" for task in ("T17", "T18", "T19"))):
        links(doc, doc.read_text(encoding="utf-8"))
    if "T20" in done:
        path = RUNS / "T20/SUMMARY.md"
        links(path, path.read_text(encoding="utf-8"))
    verify_manifest()


def verify_manifest():
    import hashlib
    manifest = (RUNS / "T20/audit.md").read_text(encoding="utf-8")
    for name in ("progress/DELIVERY_REPORT.md", "progress/runs/T9/mvp.csv",
                 "progress/runs/T9/D512.csv", "progress/runs/T16/D_free.csv",
                 "configs/ablation_v1.json", "research/performance.md"):
        data = (ROOT / name).read_bytes().replace(b"\r\n", b"\n")
        digest = hashlib.sha256(data).hexdigest()
        if f"{digest}  {name}" not in manifest.splitlines():
            raise ValueError(f"delivery manifest mismatch for {name}")
