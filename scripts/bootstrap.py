"""One-repository handoff. Never downloads, stages, commits or pushes files."""
import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "offline"
RUNS = ROOT / "progress" / "runs"
STATUS = ROOT / "progress" / "STATUS.md"
SECTIONS = ("输入与复现命令", "验收 A 的期望与实测", "验收 B 的期望与实测", "局限与下一步")


@dataclass(frozen=True)
class Card:
    key: str
    title: str
    needs: tuple
    test: str
    evidence: str
    text: str


def require(condition, message):
    if not condition:
        raise ValueError(message)


def parse_cards(text):
    cards = {}
    core = 0
    for part in text.split("\n## ")[1:]:
        header, body = part.split("\n", 1)
        key, title = header.split(" ", 1)
        require(re.fullmatch(r"[TX]\d+", key) and key not in cards, header)
        if key.startswith("T"):
            require(key == f"T{core}", "T 线编号缺失或错序")
            core += 1
        deps = re.search(r"^- 前置：(.+)$", body, re.M)
        rule = re.search(r"^- 专项：\x60(\w+)\x60 ｜ 证据：\x60([\w.-]+)\x60$", body, re.M)
        require(deps and rule, f"{key} 卡片格式不完整")
        needs = tuple(k for k in deps[1].split() if k != "-")
        require(set(needs) <= set(cards), f"{key} 未知或循环依赖")
        require(rule[1].startswith(key + "_"), f"{key} 专项名错误")
        cards[key] = Card(key, title, needs, rule[1], rule[2], part.strip())
    require(core > 0, "未找到主线卡片")
    return cards


def current(cards, done):
    return next((k for k in cards if k.startswith("T") and k not in done), None)


def eligible(cards, done, key):
    require(key in cards, f"任务不存在 {key}")
    require(key not in done, f"{key} 已验收，保留原回执")
    if key.startswith("T"):
        require(key == current(cards, done), f"不得跳号，应先做 {current(cards, done)}")
    missing = set(cards[key].needs) - done
    require(not missing, f"{key} 缺少前置 {sorted(missing)}")


def summary_template(card):
    return (f"# {card.key} {card.title}\n\n" +
            "\n\n".join("## " + title + "\n\n<填写实测>" for title in SECTIONS) + "\n")


def validate_files(card, folder):
    summary = folder / "SUMMARY.md"
    evidence = folder / card.evidence
    for path in [summary, evidence]:
        require(path.is_file() and not path.is_symlink() and path.read_bytes().strip(),
                f"缺少非空回执 {path.name}")
    if evidence.suffix == ".csv":
        with evidence.open(encoding="utf-8-sig", newline="") as f:
            rows = csv.reader(f)
            header = next(rows, [])
            require(len(header) >= 2 and all(x.strip() for x in header), "CSV 缺少列名")
            count = 0
            for row in rows:
                require(len(row) == len(header) and any(x.strip() for x in row), "CSV 行缺失或列数不符")
                count += 1
            require(count > 0, "CSV 缺少实测行")
    if evidence.suffix == ".svg":
        root = ET.parse(evidence).getroot()
        require(root.tag.split("}")[-1] == "svg" and len(root), "SVG 缺少图形内容")
    text = summary.read_text(encoding="utf-8")
    require(text.startswith("# " + card.key + " ") and "<填写实测>" not in text,
            f"{card.key} 需填写 SUMMARY.md")
    for title in SECTIONS:
        match = re.search(r"^## " + re.escape(title) + r"\n(.*?)(?=^## |\Z)", text, re.S | re.M)
        require(match and match[1].strip(), f"回执缺少 {title}")
    return {p.name: hashlib.sha256(p.read_bytes().replace(b"\r\n", b"\n")).hexdigest() for p in [summary, evidence]}


def completed(cards, runs):
    done = set()
    for report in runs.glob("*/report.json"):
        require(report.parent.name in cards, f"未知回执 {report}")
    for key, card in cards.items():
        folder = runs / key
        report = folder / "report.json"
        if report.exists():
            eligible(cards, done, key)
            data = json.loads(report.read_text(encoding="utf-8"))
            require(data["task"] == key and data["passed"] is True and card.test in data["tests"],
                    f"{key} 回执与任务不符")
            require(data["sha256"] == validate_files(card, folder), f"{key} 历史证据发生变化")
            done.add(key)
    return done


def status_text(cards, done):
    key = current(cards, done)
    info = f"下一项 **{key} {cards[key].title}**" if key else "离线主线已完成，按需指定 X 任务"
    rows = ["# 当前进度", "", info, "",
            "运行 `python3 scripts/bootstrap.py` 查看任务全文并复测。先看[断点](HANDOFF.md)和[决策](DECISIONS.md)。",
            "本页由脚本按验收回执生成，手动打勾无效。X 线的前置满足后仍需对应环境。",
            "", "| 编号 | 模块 | 前置 | 验收 |", "|---|---|---|---|"]
    for k, c in cards.items():
        if k in done:
            state = f"[已验收](runs/{k}/SUMMARY.md) · [测试](runs/{k}/report.json)"
        elif k == key:
            state = "下一项"
        else:
            state = "未验收"
        rows.append(f"| {k} | {c.title} | {' '.join(c.needs) or '—'} | {state} |")
    return "\n".join(rows) + "\n"


def tested(junit):
    cases = ET.parse(junit).findall(".//testcase")
    require(cases, "CTest 没有实际执行任何测试")
    names = []
    for case in cases:
        name = case.attrib["name"]
        require(case.get("status") in ("run", "passed") and
                not any(case.find(x) is not None for x in ("failure", "error", "skipped")),
                f"{name} 失败或跳过")
        names.append(name)
    return sorted(names)


def check_suites(cards, required, tests):
    for k in sorted(required):
        require(cards[k].test in tests, f"缺少通过的专项测试 {cards[k].test}")


def verify():
    for exe in ["cmake", "ctest"]:
        require(shutil.which(exe), f"缺少 {exe}，请参照 README 准备 CMake 3.21+")
    BUILD.mkdir(parents=True, exist_ok=True)
    report = BUILD / "ctest.xml"
    report.unlink(missing_ok=True)
    commands = [
        ["cmake", "-S", ".", "-B", "build/offline", "-DCMAKE_BUILD_TYPE=Debug",
         "-DPython3_EXECUTABLE=" + sys.executable],
        ["cmake", "--build", "build/offline", "--config", "Debug", "--parallel", "2"],
        ["ctest", "--test-dir", "build/offline", "-C", "Debug", "--output-on-failure",
         "--no-tests=error", "--output-junit", "ctest.xml"],
    ]
    for cmd in commands:
        print("+", " ".join(cmd), flush=True)
        subprocess.run(cmd, cwd=ROOT, check=True)
    return tested(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--status", action="store_true", help="read-only, no compiler needed")
    mode.add_argument("--verify", action="store_true", help="same as default")
    mode.add_argument("--start", metavar="ID", help="show card and create a non-overwriting draft")
    mode.add_argument("--finish", metavar="ID", help="verify all tests and seal a reviewed receipt")
    args = parser.parse_args()
    cards = parse_cards((ROOT / "tasks/TASK_BREAKDOWN.md").read_text(encoding="utf-8"))
    done = completed(cards, RUNS)
    key = args.finish or args.start or current(cards, done)
    if args.start or args.finish:
        eligible(cards, done, key)
    if done or STATUS.exists():
        require(STATUS.read_text(encoding="utf-8") == status_text(cards, done),
                "STATUS.md 与卡片或回执不符，先检查本地改动与合并结果")
    print("Repository:", ROOT)
    print("Next task:", current(cards, done) or "offline complete")
    if key:
        card = cards[key]
        folder = RUNS / key
        print(card.text, flush=True)
        if (folder / "SUMMARY.md").exists():
            print("已有草稿，请先读", folder / "SUMMARY.md")
    if args.status:
        return
    if args.start:
        folder.mkdir(parents=True, exist_ok=True)
        summary = folder / "SUMMARY.md"
        if not summary.exists():
            summary.write_text(summary_template(card), encoding="utf-8")
        print("Draft:", summary)
        return
    if args.finish:
        digest = validate_files(card, folder)
    tests = verify()
    check_suites(cards, done | ({key} if args.finish else set()), tests)
    for prior in done:
        previous = json.loads((RUNS / prior / "report.json").read_text(encoding="utf-8"))
        missing = set(previous["tests"]) - set(tests)
        require(not missing, f"{prior} 历史回归缺失 {sorted(missing)}")
    if args.finish:
        require(digest == validate_files(card, folder), "回归期间证据被改写，先复核")
        data = {"task": key, "passed": True, "tests": tests, "sha256": digest,
                "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "platform": platform.system(), "python": platform.python_version(),
                "command": f"python3 scripts/bootstrap.py --finish {key}", "exit_code": 0}
        with (folder / "report.json").open("x", encoding="utf-8") as out:
            json.dump(data, out, ensure_ascii=False, indent=2)
            out.write("\n")
        done.add(key)
        STATUS.write_text(status_text(cards, done), encoding="utf-8")
        print("验收回执已生成，仍需审阅、提交和推送。Next task:", current(cards, done) or "offline complete")
    else:
        print(f"PASS: {len(tests)} suites. No task marked complete.")


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure") and not stream.isatty():
            stream.reconfigure(encoding="utf-8")
    try:
        main()
    except (OSError, ValueError, KeyError, ET.ParseError, subprocess.CalledProcessError) as exc:
        sys.exit(f"ERROR: {exc}")
