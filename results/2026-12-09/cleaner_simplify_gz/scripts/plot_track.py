#!/usr/bin/env python3
"""판 궤적 그림: 진열대 · 상자 · 청소 줄 위에 청소 로봇 참 궤적(시각 색)과 청소 사건을 그린다.

python3 plot_track.py <판 폴더>... --out <png>  (판이 여럿이면 옆으로 나란히)
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]  # 한글 표지
import matplotlib.pyplot as plt  # noqa: E402 - 화면 없는 백엔드를 고른 뒤
from matplotlib.patches import Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_common as gc  # noqa: E402 - 같은 폴더 모듈(경로를 넣은 뒤)
import scenes  # noqa: E402

CLEANER = "pode3"
# 사건 표시: 코드 -> (표지, 색, 설명)
MARKS = {
    "CLEAN_LINE_UNCLEANED": ("x", "red", "못 닦음"),
    "CLEAN_BOX_GIVE_UP": ("X", "darkred", "틈 포기"),
    "CLEAN_STUCK": ("v", "orange", "갇힘"),
    "CLEAN_BOX_BACKUP": ("<", "purple", "물러남"),
}


def _rect(ax, r, **kw):
    ax.add_patch(Rectangle((r[0], r[1]), r[2] - r[0], r[3] - r[1], **kw))


def draw(ax, run_dir: Path):
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    for s in site.shelves:
        _rect(ax, s, color="0.55")
    for k, (a, b, _) in enumerate(gc.clean_plan().lines):
        ax.plot([a[0], b[0]], [a[1], b[1]], color="0.8", lw=1, zorder=1)
        ax.text(a[0], a[1], str(k), fontsize=6, color="0.4")
    cell = run_dir.name.rpartition("_")[0]
    box = scenes.box_for(cell)
    if cell not in scenes.NO_BOX_CELLS:
        _rect(ax, gc.box_rect(box.xy, box.half, box.hy), color="saddlebrown", alpha=0.8, zorder=3)
    truth, events, _ = gc.load_bag(run_dir, (CLEANER,), CLEANER)
    pts = truth[CLEANER]
    if pts:
        t0 = pts[0][0]
        sc = ax.scatter([p[1] for p in pts], [p[2] for p in pts], c=[p[0] - t0 for p in pts],
                        s=2, cmap="viridis", zorder=2)
        plt.colorbar(sc, ax=ax, fraction=0.03, label="s")
    seen = set()
    for t, code, _src, _detail in events:
        if code not in MARKS or not pts:
            continue
        p = min(pts, key=lambda q: abs(q[0] - t))  # 사건 시각에 가장 가까운 참 자세
        m, color, label = MARKS[code]
        ax.scatter([p[1]], [p[2]], marker=m, color=color, s=40, zorder=4,
                   label=None if code in seen else label)
        seen.add(code)
    ax.set_aspect("equal")
    ax.set_title(run_dir.name, fontsize=9)
    if seen:
        ax.legend(fontsize=7, loc="lower right")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    fig, axes = plt.subplots(1, len(a.runs), figsize=(6 * len(a.runs), 5), squeeze=False)
    for ax, run in zip(axes[0], a.runs):
        draw(ax, run)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130)
    print(a.out)


if __name__ == "__main__":
    main()
