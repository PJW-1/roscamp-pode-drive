# ---- 같은 순간에 끔 · 켬이 낸 길:  scenes.py <runs 폴더> <푼 bag 폴더> <out.png> ----
import bisect
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.colors import ListedColormap

from drives import DRIVES, RUNS
from judge import load, poses

runs, bags, out = sys.argv[1:]
have = {f.name for f in font_manager.fontManager.ttflist}
plt.rcParams["font.family"] = next(f for f in ("Noto Sans CJK KR", "Noto Sans CJK JP", "NanumGothic") if f in have)
plt.rcParams["axes.unicode_minus"] = False
# (달림, 늦춤, 첫 요청 뒤 s, 설명)
SCENES = (
    ("s8-2", "04", 10.0, "빨라진 장면: 물건에 막힘"),
    ("na5-1", "00", 13.5, "나빠진 장면: 막힌 칸이 로봇이 선 자리"))
fig, axes = plt.subplots(len(SCENES), 2, figsize=(11, 4.6 * len(SCENES)), constrained_layout=True)
for row, (d, p, after, what) in zip(axes, SCENES):
    run, first, _, goal = DRIVES[d]
    times, at = poses(f"{bags}/{run}_robot.mcap", RUNS[run][1])
    t = first + after
    x, y = at[bisect.bisect_right(times, t) - 1]
    for ax, cell, label in zip(row, ("off", "on"), ("끔", "켬")):
        _, kept, grids = load(f"{runs}/{cell}_{d}_p{p}", RUNS[run][1])
        g = [g for s, g in grids if s <= t][-1]
        a = np.array(g.data, dtype=np.int16).reshape(g.height, g.width)
        shade = np.where(a >= 100, 2, np.where(a >= 99, 1, 0))
        box = (g.origin_x, g.origin_x + g.width * g.resolution, g.origin_y, g.origin_y + g.height * g.resolution)
        ax.imshow(shade, origin="lower", extent=box, cmap=ListedColormap(["#ffffff", "#f3c9a5", "#4a4a4a"]), vmin=0, vmax=2)
        ways = [(s, w) for s, w in kept if s <= t]
        old, new = [w for s, w in ways if s <= t - 1.5][-1], ways[-1][1]
        ax.plot(*zip(*old), "--", color="#7a7a7a", lw=2, label="1.5 s 전에 따라가던 길")
        ax.plot(*zip(*new), color="#1261a0", lw=2.5, label="이때 키퍼가 낸 길")
        ax.add_patch(plt.Circle((x, y), 0.06, color="#c0392b", zorder=5))
        ax.plot([], [], "o", color="#c0392b", label="로봇")
        ax.plot(*goal, "*", color="#1e8449", ms=15, label="목표")
        ax.set_title(f"{what} · {label}\n{d}, 첫 요청 뒤 {after:g} s", fontsize=11)
        ax.set_xlim(0, 2.0)
        ax.set_ylim(0, 1.0)
        ax.set_aspect("equal")
axes[0][0].legend(loc="upper left", fontsize=8)
fig.suptitle("회색 = 장애물 · 벽, 주황 = 로봇 중심이 들어가면 안 되는 칸(막힘)", fontsize=10)
fig.savefig(out, dpi=110)
print(out)
