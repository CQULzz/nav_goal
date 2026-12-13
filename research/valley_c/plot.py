#!/usr/bin/env python3
"""Compare three audited Valley C runs using measured odometry only.

Usage: python3 plot.py results comparison.png
"""
import argparse
import csv
import json
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np

import world
from audit import open_csv


INK, NOTE, WALL, RULE = "#153249", "#4C687E", "#E2EBF0", "#CBDAE3"
BACK, AHEAD, PIVOT, WAIT = "#C25A13", "#007C68", "#6544B0", "#A8482E"
# Physical widths in points; rectangles in the maps use Gazebo meters.
W, H, P = 955, 892, 262
LEFT, STRIDE, TOP = 53, 302, 132
PANELS = (("original_C", "修复前", "有调头湾", False),
          ("fixed_C", "修复后", "有调头湾", False),
          ("fixed_CNoBay", "修复后", "无调头湾", True))


def select_font(tmp):
    family = "Noto Sans CJK SC"
    # Older Matplotlib versions index only the first face of a TTC.
    if not any(f.name == family for f in font_manager.fontManager.ttflist):
        from fontTools.ttLib import TTFont
        for style in ("Regular", "Bold"):
            src = Path("/usr/share/fonts/opentype/noto") / f"NotoSansCJK-{style}.ttc"
            if src.exists():
                dest = Path(tmp) / f"{style}.otf"
                with TTFont(src, fontNumber=2) as font:
                    font.save(dest)
                font_manager.fontManager.addfont(str(dest))
    return family


def rows(file):
    with open_csv(file) as stream:
        return list(csv.DictReader(stream))


def read_run(folder, no_bay):
    audit = json.loads((folder / "audit.json").read_text(encoding="utf-8"))
    steps = rows(folder / "steps.csv")
    track = rows(folder / "track.csv")
    if not steps or not track or audit["no_bay"] != no_bay:
        raise ValueError(f"missing data or wrong geometry in {folder}")
    if audit["samples"] != len(track) or audit["steps"] != len(steps):
        raise ValueError(f"run and audit counts disagree in {folder}")
    if audit["last_reason"] != steps[-1]["reason"]:
        raise ValueError(f"incorrect terminal record in {folder}")
    t, x, y, yaw = np.array([[float(r[k]) for k in ("t", "x", "y", "yaw")] for r in track]).T
    xy = np.column_stack([x, y])
    if not np.isclose(np.linalg.norm(xy[-1] - world.GOAL[:2]), audit["final_error_m"]):
        raise ValueError(f"odometry and goal error disagree in {folder}")
    return audit, steps, t, xy, np.unwrap(yaw)


def label(fig, x, y, txt, size=11, color=INK, bold=False, ha="left", **kw):
    fig.text(x/W, 1-y/H, txt, fontsize=size, va="center", color=color,
             fontweight="bold" if bold else "normal", ha=ha, **kw)


def rule(fig, x, y, end):
    fig.add_artist(Line2D([x/W, end/W], [1-y/H]*2, lw=.8, color=RULE))


def travel(xy, yaw):
    """Split at gear changes, retaining both legs even on repeated coordinates."""
    diff = np.diff(xy, axis=0)
    k = np.flatnonzero(np.linalg.norm(diff, axis=1) > 0)
    if not k.size:
        return
    heading = (yaw[k] + yaw[k+1]) / 2
    reversing = diff[k, 0]*np.cos(heading) + diff[k, 1]*np.sin(heading) < 0
    cut = (np.diff(reversing) != 0) | (np.abs(np.diff(heading)) > np.pi/8)
    for g in np.split(np.arange(len(k)), np.flatnonzero(cut)+1):
        yield reversing[g[0]], xy[k[g[0]]:k[g[-1]]+2]


def line(ax, reversing, pts):
    color = BACK if reversing else AHEAD
    ax.plot(*pts.T, lw=3.6 if reversing else 7.2, solid_capstyle="round",
            color=color, zorder=4 if reversing else 3)
    d = np.r_[0., np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    if d[-1] < 1.8:
        return
    n = max(1, int(round(d[-1]/3.3)))
    for s in (np.arange(n) + .5)*d[-1]/n:
        a, b = np.array([np.interp([s-.47, s+.47], d, p) for p in pts.T]).T
        dx, dy = b-a
        length = np.hypot(dx, dy)
        if length < .1:
            continue
        # Shift the direction glyphs sideways, never the centerline itself.
        offset = .46*np.array([-dy, dx])/length
        ax.annotate("", xy=b+offset, xytext=a+offset, zorder=5,
                    arrowprops=dict(arrowstyle="-|>", shrinkA=0, shrinkB=0, lw=1.4,
                                    color=color, mutation_scale=10))


def turns(ax, steps, t, xy, yaw):
    """Use measured yaw in each uninterrupted sequence of pivot commands."""
    times = np.searchsorted(t, [float(r["t"]) for r in steps]).clip(0, len(t)-1)
    for action, group in groupby(range(len(steps)), lambda i: steps[i]["action"]):
        if action != "pivot":
            continue
        ids = list(group)
        i = times[ids[0]]
        j = times[ids[-1]+1] if ids[-1]+1 < len(steps) else len(t)-1
        arc = yaw[j] - yaw[i]
        if abs(arc) < .02:
            continue
        a = np.linspace(yaw[i], yaw[j], 81)
        # This arc represents heading, not a traveled curve or swept envelope.
        p = xy[i] + .77*np.column_stack((np.cos(a), np.sin(a)))
        ax.plot(*p.T, color=PIVOT, lw=2.5, zorder=6)
        ax.annotate("", xy=p[-1], xytext=p[-10], zorder=7,
                    arrowprops=dict(arrowstyle="-|>", lw=1.5, mutation_scale=12,
                                    shrinkB=0, shrinkA=0, color=PIVOT))
        yield xy[i], np.degrees(arc)


def vehicle(ax, pos, yaw, a, color):
    f = np.array([np.cos(yaw), np.sin(yaw)])
    side = np.array([-f[1], f[0]])
    l, w = .5*a["vehicle_length_m"], .5*a["vehicle_width_m"]
    corners = [pos + x*l*f + y*w*side for x, y in ((1,1), (1,-1), (-1,-1), (-1,1))]
    ax.add_patch(Polygon(corners, fc=color, ec="white", lw=1, zorder=8))
    ax.add_patch(Polygon([pos + .68*l*f, pos - .4*l*f + w*.6*side,
                          pos - .18*l*f, pos - .4*l*f - w*.6*side],
                         ec="none", fc="white", zorder=9))


def callout(ax, pos, text, right, color=INK, y=None):
    x = 16.45 if right else 13.45
    ax.annotate(text, xy=pos, xytext=(x, pos[1] if y is None else y),
                ha="left" if right else "right", va="center", fontsize=10.7,
                color=color, weight="bold", zorder=10,
                arrowprops=dict(arrowstyle="-", color=color, lw=1, shrinkB=15, shrinkA=3))


def panel(fig, root, index, spec):
    directory, stage, variant, no_bay = spec
    a, steps, t, xy, yaw = read_run(root/directory, no_bay)
    count = sum(r["action"] != "stop" for r in steps)
    stationary = count == 0 and a["forward_m"] + a["reverse_m"] < .01
    if a["collisions"]:
        state, outcome = "有接触", WAIT
    elif a["reached"]:
        state, outcome = "已抵达", AHEAD
    else:
        state, outcome = ("未起步" if stationary else "未抵达"), WAIT
    x = LEFT + index*STRIDE
    label(fig, x, 107, "ABC"[index], 13, NOTE, True)
    label(fig, x+21, 107, f"{stage} · {variant}", 14, INK, True)
    label(fig, x+P-6, 107, state, 11, outcome, True, "right",
          bbox=dict(boxstyle="round,pad=.34", fc=outcome+"16", ec="none"))

    # Identical framing, north up. Include the entire navigable part of C.
    ax = fig.add_axes([x/W, 1-(TOP+2*P)/H, P/W, 2*P/H])
    ax.set_aspect("equal")
    ax.set_xlim(8.5, 21.5)
    ax.set_ylim(1, 27)
    for x0, y0, x1, y1 in world.boxes(no_bay):
        ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, facecolor=WALL, ec="none"))
    ax.set_xticks([10, 15, 20])
    ax.set_yticks(np.arange(4, 25, 4))
    ax.tick_params(length=0, labelsize=9, pad=5, colors=NOTE)
    ax.grid(color="#A0B4C3", lw=.5, alpha=.54, linestyle=(0, (2, 3)))
    for spine in ax.spines.values():
        spine.set_color(RULE)
    for rev, pts in travel(xy, yaw):
        line(ax, rev, pts)
    pivots = list(turns(ax, steps, t, xy, yaw))
    if pivots:
        pos, angle = max(pivots, key=lambda item: abs(item[1]))
        callout(ax, pos, f"转向 {abs(angle):.0f}°", True, PIVOT,
                y=max(pos[1], world.GOAL[1]+2.6))
    if a["reverse_m"] > .2:
        callout(ax, xy[0], f"倒车 {a['reverse_m']:.1f} m", True, BACK, y=xy[0,1]-1.7)
    callout(ax, xy[0], "起点即停车点" if stationary else "起点", False)
    vehicle(ax, xy[0], yaw[0], a, INK)
    goal = np.asarray(world.GOAL[:2])
    if a["final_error_m"] > 1.25:
        ax.add_patch(Circle(goal, radius=.35, ec=AHEAD, fc="white", lw=1.7, zorder=7))
        ax.add_patch(Circle(goal, radius=.15, fc=AHEAD, ec="none", zorder=8))
    callout(ax, goal, "目标朝南", False, AHEAD)
    if not stationary:
        vehicle(ax, xy[-1], yaw[-1], a, outcome)
        if not a["reached"]:
            callout(ax, xy[-1], "停车点", True, WAIT)
    angle = np.degrees(a["final_yaw_error_rad"])
    if a["reached"]:
        desc = "位置和航向均达标"
    elif stationary:
        desc = "未执行运动动作"
    elif a["final_error_m"] < .05 and angle >= np.degrees(.02):
        desc = "位置达标，航向未达标"
    else:
        desc = "未满足到达条件"
    label(fig, x+P/2, 694, desc, 12.5, outcome, True, "center")
    rule(fig, x, 714, x+P)
    stats = [(("倒车", f"{a['reverse_m']:.2f} m"),
              ("前进", f"{a['forward_m']:.2f} m"),
              ("运动动作", f"{count} 次")),
             (("位置误差", f"{a['final_error_m']:.3f} m"),
              ("航向误差", f"{angle:.2f}°"),
              ("接触样本", str(a["collisions"])))]
    for j, row in enumerate(stats):
        for col, (key, value) in enumerate(row):
            u = x + (col+.5)*P/3
            label(fig, u, 732+j*48, key, 10, NOTE, False, "center")
            label(fig, u, 751+j*48, value, 12, INK, True, "center")


def render(root, output):
    fig = plt.figure(figsize=(W/72, H/72), facecolor="white")
    label(fig, LEFT, 33, "窄谷 C 的自主脱困验证", 23, INK, True)
    label(fig, LEFT, 63, "CMU AEDE   /   Gazebo Classic   /   ROS 2", 11, NOTE)
    end = LEFT+2*STRIDE+P
    for i, (txt, color) in enumerate((("倒车", BACK), ("前进", AHEAD), ("原地转向", PIVOT))):
        u = end - 240 + 78*i
        fig.add_artist(Line2D([u/W, (u+17)/W], [1-33/H]*2, lw=3.2, color=color))
        label(fig, u+25, 33, txt, 11, INK, True)
    label(fig, end, 63, "北向上   ·   横轴 x、纵轴 y   ·   坐标单位为米", 10.5, NOTE, False, "right")
    rule(fig, LEFT, 82, end)
    for index, spec in enumerate(PANELS):
        panel(fig, root, index, spec)
    rule(fig, LEFT, 823, end)
    label(fig, LEFT, 845, "灰色为墙体。车身中的白箭头表示车头朝向，轨迹旁的箭头表示实际位移方向。", 10.5, NOTE)
    label(fig, LEFT, 867, "位置和航向误差取自末帧里程计。接触样本由车身与墙体的几何复核统计，含插值检查点。", 10.5, NOTE)
    output.parent.mkdir(exist_ok=True, parents=True)
    fig.savefig(output, dpi=160, format="png")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="result directories, including audit.json")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as tmp:
        matplotlib.rcParams.update({"font.family": select_font(tmp), "axes.unicode_minus": False})
        render(args.root, args.output)
