#!/usr/bin/env python3
"""plan_<갈래>.json · gen/costmap_<갈래>.npy로 그림(navfn_precheck.png)과 표 줄(stdout)을 낸다."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
SHELVES = [[0.654, 0.754, 1.574, 0.794], [0.704, 0.364, 1.014, 0.404],
           [1.264, 0.364, 1.574, 0.404], [0.24, 0.0, 0.26, 0.1], [0.5, 0.0, 0.52, 0.1]]
CASES = ["s0", "s1", "s1r", "m1"]
TITLE = {"s0": "s0 카트 없음 E-3→Q2", "s1": "s1 카트 W 남쪽 E-3→Q2", "s1r": "s1r 카트 W 남쪽 Q2→E-3", "m1": "m1 카트 A 남쪽 O_OUT→M_E"}
plt.rcParams["font.family"] = ["Noto Sans CJK JP", "Noto Sans CJK TC", "Noto Serif CJK KR", "DejaVu Sans"]

fig, axes = plt.subplots(4, 1, figsize=(10, 20))
for ax, case in zip(axes, CASES):
    d = json.loads((HERE / f"plan_{case}.json").read_text())
    cost = np.load(HERE / "gen" / f"costmap_{case}.npy").astype(float)
    m = d["costmap_meta"]
    ext = [m["ox"], m["ox"] + m["size_x"] * m["resolution"],
           m["oy"], m["oy"] + m["size_y"] * m["resolution"]]
    im = ax.imshow(cost, origin="lower", extent=ext, cmap="magma_r", vmin=0, vmax=254)
    for x0, y0, x1, y1 in SHELVES:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="cyan", lw=1.2))
    ax.add_patch(Rectangle((0, 0), 1.98, 0.98, fill=False, ec="cyan", lw=1.2, ls="--"))
    for x0, y0, x1, y1 in d["carts"]:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="lime", lw=2))
    path = np.loadtxt(HERE / f"plan_{case}_path.csv", delimiter=",", skiprows=1, ndmin=2)
    if path.size:
        ax.plot(path[:, 0], path[:, 1], "-", color="deepskyblue", lw=2.2, label="NavFn 경로")
    r = d["cart_ref"]
    ax.add_patch(Rectangle((r[0], r[1]), r[2] - r[0], r[3] - r[1], fill=False, ec="lime", lw=1, ls=":"))
    ax.axvspan(r[0], r[2], color="white", alpha=0.12)
    ax.plot(*d["start"][:2], "go", ms=8, label="출발")
    ax.plot(*d["goal"][:2], "r*", ms=13, label="goal")
    ax.set_title(f"{TITLE[case]}: 나옴 {d['planned']}, 통로 {d['lane']}, 길이 {d['length_m']} m")
    ax.set_xlim(-0.1, 2.08)
    ax.set_ylim(-0.1, 1.08)
    ax.set_aspect("equal")
    ax.legend(loc="upper left", fontsize=8)
    fig.colorbar(im, ax=ax, fraction=0.025, label="global costmap 비용")
fig.suptitle("A3 실물 판 전 확인: 시뮬 global costmap(static + keepout + inflation) · NavFn")
fig.tight_layout()
fig.savefig(HERE / "navfn_precheck.png", dpi=110)

for case in CASES:
    d = json.loads((HERE / f"plan_{case}.json").read_text())
    (k, v), = d["gaps"].items()
    print(f"| {case} | {d['planned']} (code {d['error_code']}) | {'/'.join(d['lane']) or '-'} "
          f"{d['lane_y_range']} | {d['length_m']} | {d['min_dist_to_cart']} | "
          f"{v['bottleneck']}{' (막힘)' if v['blocked_ge253'] else ''} |")
