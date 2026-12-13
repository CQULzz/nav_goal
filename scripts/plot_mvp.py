"""Render a static T9 comparison from mvp's five CSV files (Python standard library)."""

import argparse
import csv
from collections import defaultdict
from itertools import groupby
from math import atan2, cos, degrees, hypot, pi, sin
from pathlib import Path
import xml.etree.ElementTree as ET

INK, SUB, LINE = "#142e45", "#456177", "#c9d7df"
ACTION = {"F": "#007b68", "R": "#c54c13", "P": "#7735bd"}
LAND = {"grass": "#edf7ef", "wall": "#dce5ed", "corridor": "#ffffff", "slope": "#f9e7b8"}
NAMES = {"A": "开阔草地", "B": "单向坡", "C": "原始调头湾", "C_exit": "湾外目标",
         "C_no_bay": "移除调头湾", "D": "盲端与岔路"}
STATUS = {"blocked": "无路", "timeout": "超时", "unknown": "未知", "invalid": "无效"}


def add(parent, name, **attrs):
    return ET.SubElement(parent, name, {k.replace("_", "-"): str(v) for k, v in attrs.items()})


def label(parent, x, y, text, size=16, color=INK, weight=400, anchor="start"):
    node = add(parent, "text", x=round(x, 2), y=round(y, 2), fill=color, font_size=size,
               font_weight=weight, text_anchor=anchor)
    node.text = text


def path(parent, d, color, width, **attrs):
    add(parent, "path", d=d, fill="none", stroke=color, stroke_width=width, **attrs)


def arrow(parent, x, y, angle, color, role, length=30):
    # World headings are CCW. Translate first, then reflect the angle for SVG.
    g = add(parent, "g", transform=f"translate({x:.2f} {y:.2f}) rotate({-degrees(angle):.3f})",
            data_arrow=role)
    tip = length / 2
    path(g, f"M{-tip} 0H{tip-5}", color, 3)
    add(g, "path", d=f"M{tip} 0l-10 -6v12Z", fill=color)


def read(directory, name):
    with (directory / (name + ".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def point(row):
    return float(row["x"]), float(row["y"])


def segments(rows, planner):
    selected = (row for row in rows if row["planner"] == planner)
    for _, group in groupby(selected, lambda r: (r["leg"], r["segment"])):
        samples = list(group)
        yield samples[0]["action"], samples


def travel(samples):
    return sum(hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"]))
               for a, b in zip(samples, samples[1:]))


def rotation(samples):
    # Consecutive T3 samples span less than half a turn. Preserve wrap and sign.
    return sum((float(b["yaw"]) - float(a["yaw"]) + pi) % (2*pi) - pi
               for a, b in zip(samples, samples[1:]))


def draw_map(svg, row, layers, x, y, size, focus):
    scene = row["scene"]
    g = add(svg, "g", data_scene=scene, transform=f"translate({x} {y})")
    terrain = layers["terrain"]
    span = max(float(r["x"]) + float(r["width"]) for r in terrain)
    scale = size / span

    def project(wx, wy):
        return wx * scale, size - wy * scale

    def xy(r):
        return project(*point(r))

    # All scenes use a square domain with the origin at its lower left.
    tiles = add(g, "g", shape_rendering="crispEdges")
    for r in terrain:
        u, v = xy(r)
        w, h = scale * float(r["width"]), scale * float(r["height"])
        add(tiles, "rect", x=round(u, 3), y=round(v-h, 3), width=round(w, 3), height=round(h, 3),
            fill=LAND[r["kind"]])
    if focus:
        for n in range(5, int(span), 5):
            d = round(n * scale, 2)
            path(g, f"M0 {d}H{size}M{d} 0V{size}", "#b6c9d4", .7, stroke_dasharray="2 5")

    # Endpoints of persistent edges show adjacency only, never a motion trace.
    hubs = {r["id"]: xy(r) for r in layers["hubs"]}
    sites = defaultdict(list)
    for r in layers["hubs"]:
        sites[xy(r)].append(int(r["mask"]))
    roads = []
    for edge in layers["edges"]:
        u, v = hubs[edge["from"]]
        a, b = hubs[edge["to"]]
        roads.append(f"M{u:.1f} {v:.1f}L{a:.1f} {b:.1f}")
    if roads:
        path(g, "".join(roads), "#a4b9be", 1.4 if focus else .8)
    split = {}
    for (u, v), masks in sites.items():
        if len(masks) == 1:
            add(g, "circle", cx=round(u, 2), cy=round(v, 2), r=3 if focus else 1.6, fill="#69848b")
            continue
        split[u, v] = sorted(masks)
        pair = add(g, "g", data_split=f"{u/scale:.2f},{(size-v)/scale:.2f}")
        rad = 5 if focus else 2.5
        # Offset the marks for co-located components, never the path or road endpoints.
        for j, mask in enumerate(sorted(masks)):
            dx = 3 * rad * (j - (len(masks)-1)/2)
            add(pair, "circle", cx=round(u+dx, 2), cy=round(v, 2), r=rad, data_mask=mask,
                fill="#2673aa" if j % 2 == 0 else "#ffffff", stroke="#125d96", stroke_width=1.6)

    paths = list(segments(layers["trace"], "sparse"))
    for planner, route in (("sparse", paths), ("dense", segments(layers["trace"], "dense"))):
        dense = planner == "dense"
        for action, samples in route:
            points = [xy(s) for s in samples]
            if action == "P":
                # A pivot has no centre displacement. Show swept body angle at a fixed
                # display radius, with one signed arc for each recorded primitive.
                u, v = points[0]
                radius = (14 if focus else 7) * (.66 if dense else 1)
                angles = [float(s["yaw"]) for s in samples]
                points = [(u + radius*cos(t), v - radius*sin(t)) for t in angles]
            d = "M" + " ".join(f"{u:.1f},{v:.1f}" for u, v in points)
            style = {"stroke_dasharray": "4 5"} if dense else {}
            width = (1.8 if focus else 1.3) if dense else (6 if focus else 3.6)
            path(g, d, INK if dense else ACTION[action], width, data_action=action,
                 data_planner=planner, **style)

    for name, glyph in (("start", "S"), ("goal", "G")):
        u, v = project(float(row[name+"_x"]), float(row[name+"_y"]))
        add(g, "circle", cx=round(u, 2), cy=round(v, 2), r=12 if focus else 8,
            fill=INK, stroke="white", stroke_width=1.7)
        label(g, u, v+(5 if focus else 3.5), glyph, 14 if focus else 10, "white", 700, "middle")

    add(g, "rect", x=0, y=0, width=size, height=size, stroke=LINE, fill="none")
    if not focus:
        return

    # Compare the measured heading and displacement at the same travel sample.
    valley = scene in ("C", "C_exit", "C_no_bay")
    for act in "RF":
        moves = [seg for a, seg in paths if act == a]
        if not moves:
            continue
        seg = max(moves, key=travel)
        k = len(seg) // 2
        u, v = xy(seg[k])
        a, b = xy(seg[k-1])
        angle = atan2(b-v, u-a)
        for sign, yaw, color, role in [(1, float(seg[k]["yaw"]), INK, "heading"),
                                       (-1, angle, ACTION[act], "displacement")]:
            arrow(g, u+sign*26*sin(angle), v+sign*26*cos(angle), yaw, color, role, 34)
        if valley:
            label(g, u+52, v+6, {"R": "倒车", "F": "前进"}[act], 16, ACTION[act], 700)
    if valley:
        label(g, 18, 33, f"C  /  {NAMES[scene]}", 20, INK, 700)
        for key, title in (("start", "起点"), ("goal", "目标")):
            u, v = project(float(row[key+"_x"]), float(row[key+"_y"]))
            yaw = float(row[key+"_yaw"])
            heading = ("东", "东北", "北", "西北", "西", "西南", "南", "东南")[round(yaw*4/pi) % 8]
            path(g, f"M{u+16:.1f} {v:.1f}H415", SUB, 1)
            label(g, 425, v+6, f"{title} · 朝{heading}", 16, INK, 600)
        if split:
            u, v = min(split, key=lambda pos: abs(pos[1]-size*.42))
            path(g, f"M170 {v:.1f}H{u-16:.1f}", SUB, 1)
            label(g, 18, v-25, "同位分裂节点", 16, SUB, 600)
            for j, mask in enumerate(split[u, v]):
                tx = 26 + j*75
                add(g, "circle", cx=tx, cy=round(v, 2), r=5, stroke="#125d96", stroke_width=1.6,
                    fill="#2673aa" if j % 2 == 0 else "#ffffff")
                label(g, tx+13, v+6, f"0x{mask:02x}", 16, INK, 600)
                if mask in (4, 64):
                    label(g, tx+13, v+32, "北向" if mask == 4 else "南向", 15, SUB)
        turns = [seg for act, seg in paths if act == "P"]
        if turns:
            u, v = xy(turns[0][0])
            path(g, f"M{u+20:.1f} {v:.1f}H421", ACTION["P"], 1)
            label(g, 430, v+5, "原地转向", 16, ACTION["P"], 600)
    path(g, f"M16 {size-24}v6h{5*scale:.2f}v-6", SUB, 2)
    label(g, 15+scale*2.5, size-29, "5 m", 14, SUB, 600, "middle")


def metrics(svg, focus, traces, rows):
    label(svg, 636, 174, NAMES[focus["scene"]] + "  /  稀疏路径", 22, INK, 700)
    totals = defaultdict(float)
    for act, seg in segments(traces, "sparse"):
        totals[act] += abs(degrees(rotation(seg))) if act == "P" else travel(seg)
    for i, (act, name) in enumerate(zip("FRP", ["前进行程", "倒车行程", "原地转角"])):
        x = 636 + 211*i
        label(svg, x, 214, name, 16, SUB)
        value = f'{totals[act]:.1f}°' if act == "P" else f'{totals[act]:.2f} m'
        label(svg, x, 254, value if focus["sparse"] == "feasible" else "—", 31, ACTION[act], 700)

    label(svg, 636, 327, "路网规模与路径费用", 22, INK, 700)
    cols = [636, 888, 985, 1104, 1230]
    for i, s in enumerate(["场景", "节点", "有向边", "稀疏费用", "T5 稠密费用"]):
        label(svg, cols[i], 369, s, 15, SUB, 600, "end" if i else "start")
    for j, r in enumerate(rows):
        top = 382 + j*44
        if r == focus:
            add(svg, "rect", x=625, y=top, width=618, height=44, fill="#e2f5ef")
        path(svg, f"M625 {top}H1243", LINE, 1)
        name = r["scene"]
        values = [f'{name[0]}   {NAMES[name]}', r["hubs"], r["edges"]]
        for planner in ("sparse", "dense"):
            feasible = r[planner] == "feasible"
            values.append(f'{float(r[planner+"_cost"]):.3f}' if feasible else STATUS[r[planner]])
        for i, value in enumerate(values):
            label(svg, cols[i], top+29, value, 17, INK, 700 if r == focus else 400,
                  "end" if i else "start")
    path(svg, f"M625 {382+len(rows)*44}H1243", LINE, 1)
    if len(rows) == 1:
        label(svg, 636, 493, "搜索展开量", 21, INK, 700)
        for j, (key, name) in enumerate((("sparse", "稀疏"), ("dense", "T5 稠密"))):
            label(svg, 636, 537+40*j, name, 17, SUB)
            label(svg, 850, 537+40*j, f'{focus[key+"_expanded"]} 个状态', 17, INK, 600, "end")
            status = "可达" if focus[key] == "feasible" else focus[key+"_reason"]
            label(svg, 894, 537+40*j, status, 17, SUB)
    label(svg, 636, 681, "灰线仅示节点邻接。无路仅限本次搜索范围。", 16, SUB)


def render(directory, selected=None):
    rows = [r for r in read(directory, "mvp") if selected is None or r["scene"] == selected]
    if not rows:
        raise ValueError("no matching scenario")
    layers = {r["scene"]: defaultdict(list) for r in rows}
    for kind in ("terrain", "hubs", "edges", "trace"):
        for row in read(directory, kind):
            if row["scene"] in layers:
                layers[row["scene"]][kind].append(row)
    focus = min(rows, key=lambda r: {"C_exit": 0, "C": 1}.get(r["scene"], 2))
    height = 1088 if len(rows) > 1 else 772
    svg = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", width="1280", height=str(height),
                     viewBox=f"0 0 1280 {height}",
                     **{"font-family": "Noto Sans CJK SC, Microsoft YaHei, sans-serif"})
    add(svg, "title").text = "T9 静态路网回放与稠密搜索对照"
    add(svg, "rect", width=1280, height=height, fill="#ffffff")
    label(svg, 40, 65, "静态路网回放", 36, INK, 700)
    label(svg, 42, 104, "T9    /    已知地形    ·    北向上    ·    轨迹按采样点绘制", 17, SUB)
    arrow(svg, 660, 60, 0, INK, "heading")
    label(svg, 688, 66, "车头朝向", 17, INK, 600)
    arrow(svg, 842, 60, 0, ACTION["R"], "displacement")
    label(svg, 870, 66, "位移方向", 17, INK, 600)
    path(svg, "M1030 60h38", INK, 2.5, stroke_dasharray="5 5")
    label(svg, 1080, 66, "T5 稠密轨迹", 17, INK, 600)
    for j, (act, text) in enumerate(zip("FRP", ["前进", "倒车", "原地转向"])):
        x = [646, 828, 1030][j]
        path(svg, f"M{x} 99h32", ACTION[act], 6)
        label(svg, x+44, 105, text, 17, INK, 600)
    scene = focus["scene"]
    draw_map(svg, focus, layers[scene], 40, 144, 550, True)
    metrics(svg, focus, layers[scene]["trace"], rows)
    for j, row in enumerate(r for r in rows if r != focus):
        x = 40 + 245*j
        name = row["scene"]
        label(svg, x, 756, f"{name[0]}   {NAMES[name]}", 19, INK, 700)
        draw_map(svg, row, layers[name], x, 777, 220, False)
    for j, (key, text) in enumerate(zip(LAND, ["开阔地", "硬障碍", "窄道", "坡面"])):
        x = 40 + j*132
        add(svg, "rect", x=x, y=height-53, width=23, height=17, fill=LAND[key], stroke=LINE)
        label(svg, x+34, height-38, text, 16, SUB)
    label(svg, 1240, height-38, "S   起点       G   目标       ·       各图独立缩放", 16, SUB, 500, "end")
    ET.indent(svg)
    return ET.ElementTree(svg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Directory containing mvp.csv and its layers")
    parser.add_argument("output", type=Path, help="Destination SVG")
    parser.add_argument("--scene", choices=NAMES, help="Show only one of the recorded scenes")
    args = parser.parse_args()
    render(args.directory, args.scene).write(args.output, encoding="utf-8", xml_declaration=True)
