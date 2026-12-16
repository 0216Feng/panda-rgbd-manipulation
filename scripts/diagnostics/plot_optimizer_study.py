#!/usr/bin/env python3
"""Budget curves and matched breakdown for verified, complete optimizer trials."""
import argparse
import html
import math

from archive_optimizer_study import BASE, verify
from optimizer_study import METHODS, BUDGETS

INK = "#132e40"
MUTED = "#49667b"
COLORS = ["#4056a1", "#c0601b", "#007969"]


def panels(summary, zh=False):
    def tr(en, cn):
        return cn if zh else en

    names = ["Informed RRT*", "BIT*¹", tr("Staged", "分阶段策略")]

    def arm(b, name):
        return summary["by_budget"][str(b)]["methods"][name]

    def compare(b, name):
        return summary["by_budget"][str(b)]["against"][name]["quality"]["barrier"]

    svg = []

    def text(x, y, s, sz=16, color=INK, bold=False, anchor="start"):
        svg.append(
            f'<text x="{x}" y="{y}" font-size="{sz}" fill="{color}" font-weight="{650 if bold else 400}" text-anchor="{anchor}">{html.escape(str(s))}</text>'
        )

    def line(x, y, x2, y2, color, width=1, pattern=""):
        dash = f' stroke-dasharray="{pattern}"' if pattern else ""
        svg.append(
            f'<line x1="{x}" y1="{y}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{width}"{dash}/>'
        )

    def dot(x, y, index, caption):
        color = COLORS[index]
        svg.append(
            f'<g fill="{color}" stroke="white" stroke-width="1.7"><title>{html.escape(caption)}</title>'
        )
        if index == 0:
            svg.append(f'<circle cx="{x}" cy="{y}" r="7"/>')
        elif index == 1:
            svg.append(f'<rect x="{x-6}" y="{y-6}" width="12" height="12"/>')
        else:
            svg.append(f'<path d="M{x} {y-8}l8 8-8 8-8 -8Z"/>')
        svg.append("</g>")

    title = tr("Planning under three time budgets", "三档时间预算下的运动规划")
    svg.append('<rect width="1160" height="776" rx="18" fill="#f5f8fa"/>')
    text(40, 55, title, 31, INK, True)
    text(1120, 51, "PANDA  /  v1.3     +     OMPL 1.7", 16, MUTED, True, "end")
    for i, name in enumerate(names):
        x = [54, 286, 454][i]
        dot(x, 100, i, name)
        text(x + 16, 106, name, 18, INK, True)
    text(
        1120,
        106,
        tr("40 tasks  ×  3 methods  ×  3 budgets", "40 组任务 × 3 种方法 × 3 档预算"),
        17,
        MUTED,
        False,
        "end",
    )
    for col, (label, fn) in enumerate(
        [
            (
                tr("Exact solves · all 40 tasks", "精确求解率 · 全部 40 组"),
                lambda m: m["solved"] / m["tasks"],
            ),
            (
                tr(
                    "Barrier solves with ≥5 mm clearance · 24 tasks",
                    "净空 ≥5 mm 的障碍任务完成率 · 24 组",
                ),
                lambda m: m["above_clearance"] / 24,
            ),
        ]
    ):
        x0 = 40 + col * 558
        text(x0, 159, label, 19, INK, True)
        for v in (0, 0.25, 0.5, 0.75, 1):
            y = 398 - 200 * v
            line(x0 + 62, y, x0 + 509, y, "#c9d7e1")
            text(x0 + 51, y + 5, f"{100*v:.0f}%", 14, MUTED, False, "end")
        for i, k in enumerate(METHODS):
            pts = []
            for j, b in enumerate(BUDGETS):
                v = fn(arm(b, k))
                x = x0 + 99 + j * 186 + (i - 1) * 11
                y = round(398 - 200 * v, 2)
                pts.append((x, y, v))
            for u, v in zip(pts, pts[1:]):
                line(u[0], u[1], v[0], v[1], COLORS[i], 2.8)
            for j, (x, y, v) in enumerate(pts):
                dot(x, y, i, f"{names[i]} · {BUDGETS[j]} s · {v*100:.1f}%")
        for j, b in enumerate(BUDGETS):
            text(x0 + 99 + j * 186, 427, f"{b} s", 16, MUTED, False, "middle")
    line(40, 453, 1120, 453, "#c9d7e1")
    text(
        40,
        491,
        tr(
            "Barrier cost reduction · staged vs each reference",
            "障碍轨迹代价降幅 · 分阶段策略相对各对照",
        ),
        21,
        INK,
        True,
    )
    text(
        1120,
        491,
        tr("Median of exact pairs  ·  95% bootstrap interval", "精确配对中位数 · 95% 重采样区间"),
        16,
        MUTED,
        False,
        "end",
    )
    all_bounds = [
        v * 100
        for k in METHODS[:2]
        for b in BUDGETS
        for v in compare(b, k)["gain_bootstrap95"] or []
    ]
    lo = math.floor(min([-5, *all_bounds]) / 5) * 5
    hi = math.ceil(max([10, *all_bounds]) / 5) * 5

    def cy(v):
        return round(649 - 115 * (v - lo) / (hi - lo), 1)

    for v in (lo, 0, hi):
        line(108, cy(v), 1112, cy(v), "#91aabc" if v == 0 else "#c9d7e1")
        text(97, cy(v) + 5, f"{v:.0f}%", 14, MUTED, False, "end")
    line(108, cy(5), 1112, cy(5), "#70818d", 1, "4 4")
    for i, k in enumerate(METHODS[:2]):
        previous = None
        for j, b in enumerate(BUDGETS):
            x = 259 + 341 * j + (i - 0.5) * 130
            c = compare(b, k)
            if c["matched"]:
                med = 100 * c["gain"]["median"]
                bottom, top = [cy(100 * z) for z in c["gain_bootstrap95"]]
                if previous:
                    line(*previous, x, cy(med), COLORS[i], 2)
                line(x, top, x, bottom, COLORS[i], 2)
                for edge in [bottom, top]:
                    line(x - 5, edge, x + 5, edge, COLORS[i], 1.5)
                dot(x, cy(med), i, names[i])
                previous = (x, cy(med))
                desc = f"{med:+.1f}% · n={c['matched']}"
            else:
                desc = "n=0"
                previous = None
            text(x, 681, desc, 15, COLORS[i], True, "middle")
            if i == 0:
                text(x + 65, 708, f"{b} s", 16, MUTED, False, "middle")
    text(
        40,
        750,
        tr(
            "¹ Graph pruning disabled. Dashed line at +5%. Fewer than 20 matched pairs cannot establish a quality advantage.",
            "¹ BIT* 关闭图剪枝。虚线为 +5% 门槛。共同精确解少于 20 对时，质量优势证据不足。",
        ),
        16,
        MUTED,
    )
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="776" viewBox="0 0 1160 776" role="img" '
        'font-family="Segoe UI, Microsoft YaHei, Noto Sans CJK SC, sans-serif">'
        f"<title>{title}</title>\n" + "\n".join(svg) + "\n</svg>\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    data, _ = verify()
    for zh in [False, True]:
        plot = panels(data, zh)
        dest = BASE / ("budgets.zh-CN.svg" if zh else "budgets.svg")
        if args.check:
            if dest.read_text(encoding="utf-8") != plot:
                raise ValueError("stale visualization")
        else:
            with dest.open("x", encoding="utf8", newline="\n") as stream:
                stream.write(plot)
