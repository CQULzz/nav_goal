"""Rebuild the X1 evidence section from the reviewed CSV, without downloading papers."""
import argparse
import re
from urllib.parse import urlsplit

import delivery

SOURCES = delivery.RUNS / "X1/sources.csv"
REPORT = delivery.ROOT / "research/literature.md"
START = "<!-- X1 sources -->"
END = "<!-- end X1 sources -->"


def locations(value, pages):
    """One-based PDF pages followed by a section, equation, figure or similar anchor."""
    parts = []
    for entry in value.split(" / "):
        match = re.fullmatch(r"([1-9]\d*)(?:–([1-9]\d*))? "
                             r"(?:摘要|(?:§|图|表|式|算法|定义|假设|定理)[(IVX0-9].*)", entry)
        if not match or not 1 <= int(match[1]) <= int(match[2] or match[1]) <= pages:
            raise ValueError(f"bad locator {entry!r} for {pages} pages")
        parts.append((match[1], entry))
    return parts


def validate(rows):
    for key in ("work", "title", "record_url", "pdf_url"):
        if len(rows) != 8 or len({r[key] for r in rows}) != len(rows):
            raise ValueError(f"expected eight distinct values for {key}")
    for row in rows:
        if not all(s and s.strip() for s in row.values()):
            raise ValueError(f"incomplete source {row['work']}")
        for key in ("record_url", "pdf_url", "code_url"):
            url = urlsplit(row[key])
            if url.scheme != "https" or not url.hostname or (url.fragment and key == "pdf_url"):
                raise ValueError(f"invalid {key} for {row['work']}")
        for key in ("evidence_at", "limit_at"):
            locations(row[key], int(row["pdf_pages"]))


def citation(row, key):
    links = []
    for first, label in locations(row[key], int(row["pdf_pages"])):
        pages, anchor = label.split(" ", 1)
        links.append(f"[第 {pages} 页 {anchor}]({row['pdf_url']}#page={first})")
    return "、".join(links)


def render(report, rows):
    validate(rows)
    if report.count(START) != 1 or report.count(END) != 1 or report.index(END) < report.index(START):
        raise ValueError("missing or ambiguous X1 section")
    sections = []
    for row in rows:
        commit = re.search(r"/(?:tree|blob)/([0-9a-f]{40})", row["code_url"])
        version = row["code_status"] + (f" · {commit[1][:10]}" if commit else "")
        sections.append("\n\n".join([
            f"### {row['work']}",
            f"{row['authors']}（{row['year']}）。[{row['title']}]({row['record_url']})。"
            f"{row['edition']}。[原文共 {row['pdf_pages']} 页]({row['pdf_url']})",
            f"**原文证据**　{row['evidence']} {citation(row, 'evidence_at')}",
            f"**适用边界**　{row['limitation']} {citation(row, 'limit_at')}",
            f"**本仓待检验假设**　{row['hypothesis']}",
            f"**代码版本**　[{version}]({row['code_url']})",
        ]))
    before, after = report.split(START)[0], report.split(END)[1]
    return before + START + "\n\n" + "\n\n".join(sections) + "\n\n" + END + after


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="replace only the evidence section")
    args = parser.parse_args()
    current = REPORT.read_text(encoding="utf-8")
    updated = render(current, delivery.read(SOURCES))
    delivery.links(REPORT, updated)
    if args.write:
        REPORT.write_text(updated, encoding="utf-8")
    elif updated != current:
        raise SystemExit("X1 report differs from sources.csv")
    print("X1: eight sources and local links checked.")
