"""회전 안전 판 궤적 그림(12-09 stage1c_boxq_track.png와 같은 꼴). WSL에서 ROS 환경 + 설치본 source 뒤:

python3 plot_rs.py <판 폴더> [<판 폴더> ...] --out out.png [--zoom x0,x1,y0,y1]

판마다 한 칸: v7 벽 · 진열대(회색), 카트(갈색), 청소 줄(옅은 선), 판정 로봇 참 자세 궤적(시각 색),
ROTATE_GUARD 옮기기 · BLOCKED 진입 · 못 닦음 표지. --zoom을 주면 그 둘레만 크게 그린 칸을 아래 줄에 더한다.
글자는 WSL에 한글 글꼴이 없어 영어로 쓴다.
"""
from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

import gz_common as gc  # noqa: E402
import rs_judge as rj  # noqa: E402
import scenes  # noqa: E402

SHIFT = re.compile(r"ROTATE_GUARD kind=shift site=(\S+) leg=\S+ d=([-+\d.]+) spot=\(([-\d.]+),([-\d.]+)\)")


def solids():
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    return site.bounds(), [tuple(r) for r in (getattr(site, "sim_shelves", None) or ())]


def draw(ax, run_dir: Path, data, view=None):
    scene, cell, _ = scenes.rs_run(run_dir.name)
    sc = scenes.RS_SCENES[scene]
    (bx0, by0, bx1, by1), shelves = solids()
    ax.add_patch(Rectangle((bx0, by0), bx1 - bx0, by1 - by0, fill=False, ec="0.3", lw=1))
    for a, b, c, d in shelves:
        ax.add_patch(Rectangle((a, b), c - a, d - b, color="0.55"))
    if sc.cleaner:
        for (p, q, *_rest) in gc.clean_plan().lines:
            ax.plot([p[0], q[0]], [p[1], q[1]], color="0.85", lw=0.8, zorder=1)
    rect = scenes.rs_cart_rect(scene)
    if rect is not None:
        x0, y0, x1, y1 = rect
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#a0522d", alpha=0.85, zorder=3))
    truth, events, f, log_lines = data
    t_end = max((s[-1][0] for s in truth.values() if s), default=1.0)
    for r in sc.robots:
        seq = truth.get(r) or []
        if not seq:
            continue
        xs, ys, ts = [s[1] for s in seq], [s[2] for s in seq], [s[0] for s in seq]
        sca = ax.scatter(xs, ys, c=ts, s=1.2, cmap="viridis", vmin=0, vmax=t_end, zorder=4)
        last = seq[-1]
        poly = gc.body_poly(last[1], last[2], last[3])
        ax.add_patch(Polygon(poly, closed=True, fill=False, ec="k", lw=0.6, zorder=5))
    for b in f["blocked"]:
        if b.get("pose"):
            ax.plot(b["pose"][0], b["pose"][1], "v", color="orange", ms=6, zorder=6)
    for line in log_lines:
        m = SHIFT.search(line)
        if m:
            ax.plot(float(m.group(3)), float(m.group(4)), "o", mfc="none", mec="magenta", ms=7, mew=1.4, zorder=7)
    for u in gc.uncleaned_lines(events, scenes.CLEANER) if sc.cleaner else []:
        if u["box"] is not None:
            ax.plot(*u["box"], "x", color="red", ms=7, mew=1.6, zorder=6)
    gap = f["min_gap_mm"]
    ax.set_title(f"{run_dir.name}  min gap {gap} mm" if gap is not None else run_dir.name, fontsize=9)
    ax.set_aspect("equal")
    if view:
        ax.set_xlim(view[0], view[1])
        ax.set_ylim(view[2], view[3])
    else:
        ax.set_xlim(bx0 - 0.02, bx1 + 0.02)
        ax.set_ylim(by0 - 0.02, by1 + 0.02)
    return sca if truth else None


def load(run_dir: Path):
    scene, _, _ = scenes.rs_run(run_dir.name)
    sc = scenes.RS_SCENES[scene]
    truth, events, _pairs = gc.load_bag(run_dir, sc.robots, sc.robots[0])
    f = rj.load(run_dir)
    log = run_dir / "launch.log"
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines() if log.exists() else []
    return truth, events, f, lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--zoom", default="")
    a = ap.parse_args()
    view = [float(v) for v in a.zoom.split(",")] if a.zoom else None
    rows = 2 if view else 1
    n = len(a.runs)
    fig, axes = plt.subplots(rows, n, figsize=(6.2 * n, 3.4 * rows + (1.6 if view else 0)), squeeze=False)
    for k, run in enumerate(a.runs):
        data = load(run)
        sca = draw(axes[0][k], run, data)
        if sca is not None:
            fig.colorbar(sca, ax=axes[0][k], fraction=0.025, label="sim s")
        if view:
            draw(axes[1][k], run, data, view)
    axes[0][0].plot([], [], "v", color="orange", label="BLOCKED")
    axes[0][0].plot([], [], "o", mfc="none", mec="magenta", label="guard shift spot")
    axes[0][0].plot([], [], "x", color="red", label="uncleaned (box point)")
    axes[0][0].legend(loc="lower right", fontsize=7)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130)
    print(a.out)


if __name__ == "__main__":
    main()
