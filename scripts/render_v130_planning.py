#!/usr/bin/env python3
"""Render bilingual offline plots from the archived final trajectories."""
from html import escape
import argparse
import json
from pathlib import Path
from statistics import median
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
from diagnostics.report_v13_dual import LABELS, groups
from diagnostics.archive_v13_split import read, replay

DATA = ROOT / "docs/releases/v1.3-dual"
WIDTH = 1120
INK = "#122f43"
MUTED = "#506677"
GREEN = "#007866"
ORANGE = "#b2491e"


def load_study():
    decision = replay(DATA, dual=True)
    rows = []
    for block, name in enumerate(("primary", "reserve")):
        path = DATA / (name + ".json")
        if path.is_file():
            rows += groups(read(path)["entries"], block)
    return decision, rows


def gain(t):
    a, b = t["standard"], t["staged"]
    if not (a["solved"] and b["solved"]):
        return None
    return 100 * (1 - b["cost"] / a["cost"])


def plot(decision, rows, zh):
    def tr(en, cn):
        return cn if zh else en

    barriers = [t for t in rows if t["staged"]["task"].endswith("_barrier")]
    free = [t for t in rows if t not in barriers]
    a = sum(t["upstream"]["solved"] for t in rows)
    b = sum(t["staged"]["solved"] for t in rows)
    n = len(rows)
    body = []

    def text(x, y, label, size=18, color=INK, weight=400, anchor="start"):
        body.append(
            f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}">{escape(str(label))}</text>'
        )

    def line(x, y, x2, y2, color, width=1, dash=""):
        pattern = f' stroke-dasharray="{dash}"' if dash else ""
        body.append(
            f'<line x1="{x}" y1="{y}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{width}"{pattern}/>'
        )

    title = tr("Planning in a three-second stage budget", "每阶段 3 秒的运动规划")
    body.append('<rect width="1120" height="660" rx="20" fill="#f7fafb"/>')
    text(44, 60, title, 34, INK, 700)
    text(1076, 56, "PANDA   /   RGB-D     1.3", 18, MUTED, 600, "end")
    text(44, 111, tr("Exact tasks", "精确求解"), 22, INK, 700)
    for i, (label, k, color) in enumerate(
        [("RRT*", a, "#587994"), (tr("Staged", "分阶段策略"), b, GREEN)]
    ):
        y = 148 + 42 * i
        text(44, y + 5, label, 19)
        line(260, y, 930, y, "#dfe9ee", 17)
        line(260, y, 260 + 670 * k / n, y, color, 17)
        text(1076, y + 6, f"{k} / {n}", 22, color, 700, "end")
    line(44, 226, 1076, 226, "#cbdbe2")
    text(
        44,
        268,
        tr("Cost reduction vs standard RRTConnect", "相对标准 RRTConnect 的积分代价降幅"),
        23,
        INK,
        700,
    )
    text(
        1076, 268, tr("One dot per matched task", "每个点代表一对共同精确解"), 17, MUTED, 400, "end"
    )
    for y, subset, label, gate in [
        (351, barriers, tr("Barrier", "障碍"), 5),
        (510, free, tr("Free space", "无障碍"), -1),
    ]:
        points = sorted((gain(t), t["staged"]["task"]) for t in subset if gain(t) is not None)
        if not points:
            raise ValueError("no paired outcomes")
        values = [p[0] for p in points]
        lo, hi = min(0, gate, min(values)), max(0, gate, max(values))
        pad = (hi - lo) * 0.09
        lo, hi = lo - pad, hi + pad

        def x(v):
            return round(265 + (v - lo) / (hi - lo) * 777, 1)

        text(44, y - 25, label, 20, INK, 700)
        text(
            44,
            y + 13,
            f"{median(values):+.2f}%",
            31,
            GREEN if median(values) >= gate else ORANGE,
            700,
        )
        text(44, y + 45, f"{len(values)} / {len(subset)} " + tr("paired", "配对"), 16, MUTED)
        line(265, y + 32, 1042, y + 32, "#b7cdd8")
        line(x(0), y - 44, x(0), y + 32, "#849eae", 1)
        line(x(gate), y - 49, x(gate), y + 32, ORANGE, 2, "5 5")
        text(x(gate), y - 55, tr("Gate ", "门槛 ") + f"{gate:+d}%", 15, ORANGE, 600, "middle")
        for j, (v, task) in enumerate(points):
            cy = y - 4 + ((j * 3) % 5 - 2) * 12
            color = GREEN if v >= gate else "#5b7592"
            body.append(
                f'<circle cx="{x(v)}" cy="{cy}" r="6" fill="{color}" stroke="white"><title>{escape(task)}  {v:+.3f}%</title></circle>'
            )
        for pos, v in [(265, lo), (1042, hi)]:
            text(pos, y + 57, f"{v:+.1f}%", 15, MUTED, 400, "middle")
    text(
        44,
        624,
        tr(
            "Medians use exact pairs only. Scales differ by scene. Failed trials stay in the solve-rate denominator.",
            "降幅取配对中位数，两类场景的横轴刻度不同。求解率保留所有失败任务。",
        ),
        17,
        MUTED,
    )
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 660" width="1120" height="660" '
        'font-family="Segoe UI, Noto Sans CJK SC, Microsoft YaHei, sans-serif" role="img">'
        f"<title>{title}</title>\n" + "\n".join(body) + "\n</svg>\n"
    )


def explorer(rows):
    data = []
    for t in rows:
        r = t["staged"]
        data.append(
            dict(
                task=r["task"],
                seed=r["seed"],
                gain=gain(t),
                methods=[
                    dict(
                        name=k,
                        ok=v["solved"],
                        cost=v["cost"],
                        clearance=v["clearance"],
                        first=[s["first_s"] for s in v["stages"]],
                        stages=v["final_stages"],
                        timeout=bool(v["timeout_codes"]),
                    )
                    for k, v in sorted(
                        t.items(),
                        key=lambda kv: ["upstream", "accelerated", "standard", "staged"].index(
                            kv[0]
                        ),
                    )
                ],
            )
        )
    return TEMPLATE.replace(
        "DATA_HERE",
        json.dumps(data, ensure_ascii=True, separators=(",", ":"), allow_nan=False).replace(
            "<", "\\u003c"
        ),
    )


TEMPLATE = """<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Panda RGB-D · 1.3 · Planning</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;background:#f2f6f8;color:#122f43;font:16px/1.55 system-ui,sans-serif;max-width:1080px;padding:32px 18px}
header,nav,.line{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:12px}
header{letter-spacing:.1em;color:#31556b;font-weight:700}h1{font-size:clamp(22px,4vw,36px);margin:26px 0 6px}
button,select{font:inherit;border:1px solid #afc3cd;border-radius:7px;padding:8px 12px;background:white;color:inherit}
button{cursor:pointer}button:hover{background:#e0eff0}button:disabled{opacity:.35}select{max-width:100%}
nav{margin:24px 0}article{padding:22px;background:white;border-radius:14px;margin-bottom:15px}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}td,th{text-align:right;padding:13px 10px;border-bottom:1px solid #d9e4e9;white-space:nowrap}
td:first-child,th:first-child{text-align:left}th{color:#526e7e;font-size:14px}
small,footer,p{color:#516c7c}strong{font-size:24px;color:#007565}h2{font-size:20px;margin:0 0 12px}
.scroll{overflow:auto}.focus{background:#eef8f5}.warning{color:#a24416}footer{font-size:14px;margin-top:18px}
.bar{display:flex;height:26px;margin:8px 0 22px}.bar span{border-right:2px solid white}.key{display:inline-block;width:11px;height:11px}
</style>
<header>PANDA RGB-D &nbsp; / &nbsp; 1.3 <button id="lang">English</button></header>
<h1 id="heading"></h1><p id="intro"></p>
<nav><button id="back">←</button><select id="case" aria-label="Task"></select><button id="next">→</button></nav>
<article><div class="line"><h2 id="scenario"></h2><small id="seed"></small></div>
<div class="scroll"><table><thead id="columns"></thead><tbody id="table"></tbody></table></div>
<div class="line"><p id="delta"></p><strong id="gain"></strong></div></article>
<article><h2 id="barsTitle"></h2><div id="key"></div><div id="bars"></div><small id="scale"></small></article>
<footer id="note"></footer>
<script>
"use strict";
const records=DATA_HERE;
const $=id=>document.getElementById(id),set=(id,s)=>$(id).textContent=s;
const colors=["#496785","#008775","#d8882a"];
let zh=true;
const tr=(cn,en)=>zh?cn:en;
const fmt=(n,d=3)=>n==null?"—":n.toFixed(d);
const names=()=>["RRT*",tr("加速软代价 RRT*","Accelerated RRT*"),tr("标准 RRTConnect","Stock RRTConnect"),tr("分阶段策略","Staged planning")];
function render(){
 const index=$("case").selectedIndex, r=records[index], m=names(),g=r.gain;
 document.documentElement.lang=zh?"zh-CN":"en";
 set("lang",tr("English","简体中文"));
 set("heading",tr("三秒预算下的路径规划","Path planning with a three-second stage budget"));
 set("intro",tr("逐项查看四种方法的真实记录。原生 RRT* 对照求解率，标准 RRTConnect 对照轨迹质量。","Explore four methods per input. RRT* anchors solve rate and stock RRTConnect anchors trajectory quality."));
 $("back").disabled=index===0;$("next").disabled=index+1===records.length;
 const tokens=r.task.split("_");
 const family={baseline:tr("基本","Baseline"),wide:tr("大跨度","Wide"),mirrored:tr("镜像","Mirrored")};
 set("scenario",family[tokens[2]]+" · "+(tokens[3]==="none"?tr("无障碍","Free space"):tr("障碍","Barrier")));
 set("seed","Seed "+r.seed+"  ·  "+(index+1)+" / "+records.length);
 $("columns").innerHTML="<tr>"+[tr("方法","Planner"),tr("结果","Outcome"),tr("积分代价","Cost"),tr("最小净空 mm","Min clearance mm"),tr("各段精确首解 ms","First exact by stage, ms")].map(s=>"<th>"+s+"</th>").join("")+"</tr>";
 $("table").innerHTML=r.methods.map((v,i)=>{
   const outcome=v.ok?tr("精确解","Exact"):v.timeout?tr("超时","Timeout"):tr("未完成","Failed");
   const gap=v.clearance;
   return '<tr class="'+(i===3?'focus':'')+'"><td>'+m[i]+'</td><td>'+outcome+'</td><td>'+fmt(v.cost)+'</td><td class="'+(gap!=null&&gap<.005?'warning':'')+'">'+(gap==null?"—":fmt(gap*1000))+'</td><td>'+v.first.map(t=>t==null?"—":fmt(t*1000,1)).join(" / ")+'</td></tr>';
 }).join("");
 set("delta",tr("分阶段策略相对标准 RRTConnect 的代价降幅","Staged cost reduction vs stock RRTConnect"));
 set("gain",g==null?tr("无配对","Unpaired"):(g>0?"+":"")+fmt(g,2)+"%");
 $("gain").className=g!=null&&g<0?"warning":"";
 set("barsTitle",tr("最终轨迹的分段代价","Cost by final trajectory stage"));
 const stages=zh?["预抓取","转运","回零"]:["Pre-grasp","Transfer","Return home"];
 $("key").innerHTML=stages.map((s,i)=>'<span class="key" style="background:'+colors[i]+'"></span> '+s).join(" &nbsp; ");
 const max=Math.max(1,...r.methods.map(v=>v.cost||0));
 $("bars").innerHTML=r.methods.map((v,i)=>!v.ok?"":'<div class="line"><b>'+m[i]+'</b><small>'+v.stages.map(s=>fmt(s.cost)).join(" + ")+'</small></div><div class="bar">'+v.stages.map((s,j)=>'<span title="'+stages[j]+" "+fmt(s.cost)+'" style="background:'+colors[j]+';width:'+(100*s.cost/max)+'%"></span>').join("")+'</div>').join("");
 set("scale",tr("每个任务共用一把刻度尺，最长条对应此任务的最高代价。数值越低越好。","Bars share a scale within this task. The longest bar is the largest cost. Lower is better."));
 set("note",tr("每阶段设置 3 秒。净空低于 5 mm 标橙色。破折号表示无测量值或无适用障碍。首解时间与完整规划耗时分开记录。","Each stage has a configured 3 s budget. Orange highlights clearance below 5 mm. Dashes mark missing or inapplicable measurements. First solution times exclude subsequent refinement."));
}
$("case").innerHTML=records.map(r=>"<option>"+r.task+"</option>").join("");
$("case").selectedIndex=records.findIndex(r=>r.task.endsWith("barrier")&&r.gain!=null);
if($("case").selectedIndex<0)$("case").selectedIndex=0;
$("lang").onclick=()=>{zh=!zh;render()};
$("back").onclick=()=>{$("case").selectedIndex--;render()};
$("next").onclick=()=>{$("case").selectedIndex++;render()};
$("case").onchange=render;
render();
</script>
</html>
"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    decision, rows = load_study()
    outputs = {
        "results.svg": plot(decision, rows, False),
        "results.zh-CN.svg": plot(decision, rows, True),
        "explore.html": explorer(rows),
    }
    for name, text in outputs.items():
        path = DATA / name
        if args.check:
            if path.read_text(encoding="utf-8") != text:
                raise ValueError("stale report " + name)
        else:
            with path.open("x", encoding="utf-8", newline="\n") as f:
                f.write(text)


if __name__ == "__main__":
    main()
