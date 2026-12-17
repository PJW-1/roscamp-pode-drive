#!/usr/bin/env python3
"""길이 바뀐 다리 하나의 그림: 처음 길 → 바뀐 길 → 실제로 지난 자리, 상자 4개.
route.py <판 폴더> <로봇> <다리 시작 t0> <출력.png>   t0은 legs.csv의 값"""
import sys
from pathlib import Path

import judge as jd
import matplotlib
import metrics as mt

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

plt.rcParams["font.family"] = "Noto Sans CJK JP"
folder, robot, t0, out = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), sys.argv[4]
truth, plans = jd.read_bag(folder)
leg = min(jd.legs_of(plans[robot]), key=lambda g: abs(g["t0"] - t0))
said = [(float(m[1]), m[4]) for m in jd.LOG.finditer((folder / "launch.log").read_text(errors="replace"))
        if m[2] == robot and m[3] == "plan_keep" and m[4].startswith("changed the route")]
changes = [(t, s) for t, s in said if leg["t0"] - 1.0 <= t <= leg["t1"]]
track = [p for p in truth[robot] if leg["t0"] <= p[0] <= leg["t1"]]
fig, ax = plt.subplots(figsize=(10, 5.6))
for r in mt.arena_rects():
    ax.add_patch(Polygon(r, color="#8a8a85"))
for name, r in jd.boxes(folder).items():
    ax.add_patch(Polygon(r, color="#eb6834"))
    ax.annotate({"middle_1": "가운데 앞", "middle_2": "가운데 뒤", "south": "아래", "yard": "주차 칸 앞"}[name],
                (sum(p[0] for p in r) / 4, sum(p[1] for p in r) / 4), ha="center", va="center", fontsize=7)
ax.plot(*zip(*leg["first"], strict=True), color="#2a78d6", lw=2, ls="--", label="처음 길")
for k, (t, why) in enumerate(changes):
    new = next((pts for at, pts in plans[robot] if at >= t - 0.05 and pts), None)
    if new:
        ax.plot(*zip(*new, strict=True), color=["#1baf7a", "#eda100", "#4a3aa7"][k % 3], lw=2,
                label=f"+{t - leg['t0']:.1f} s 바뀐 길: {why[18:80]}")
ax.plot([p[1] for p in track], [p[2] for p in track], color="#3a3a38", lw=1.2, label="실제로 지난 자리")
ax.plot(*track[0][1:3], "o", color="#3a3a38", ms=6)
ax.set(xlim=(-0.03, 2.03), ylim=(-0.03, 1.02), aspect="equal", xlabel="x (m)", ylabel="y (m)",
       title=f"{folder.name} {robot}: 목표 ({leg['goal'][0]:.2f}, {leg['goal'][1]:.2f})")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), fontsize=8, frameon=False)
fig.savefig(out, dpi=140, bbox_inches="tight")
