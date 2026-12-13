#!/usr/bin/env python3
"""D2 다리별 길 그림: python3 plot_paths.py <원자료 폴더> [갈래=L1]
각 다리의 첫 성공 호출 길을 NavFn과 고른 Lattice 갈래로 겹쳐 그린다(막힌 칸은 회색).
<원자료 폴더>/paths_<장면>.png로 쓴다. 길이 없는 다리는 제목에 "no path"를 붙인다."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import importlib.util  # noqa: E402

import body  # noqa: E402

# body가 다른 판 폴더를 sys.path에 넣으므로 이 폴더의 summarize.py를 경로로 읽는다
_spec = importlib.util.spec_from_file_location("d2_summarize", HERE / "summarize.py")
_summarize = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_summarize)
map_of = _summarize.map_of

COLORS = {"navfn": "#2f6fd0", "lattice": "#d9661f"}
MARGIN = 0.12


def first_paths(folder: Path, label: str, scene: str) -> dict:
    out = {}
    f = folder / f"{label}.{scene}.paths.jsonl"
    if not f.exists():
        return out
    for line in f.read_text(encoding="utf-8").splitlines():
        p = json.loads(line)
        if p["leg"] not in out or (not out[p["leg"]]["ok"] and p["ok"]):
            out[p["leg"]] = p
    return out


def draw(folder: Path, scene: str, lattice: str) -> Path:
    grid = body.Grid(map_of(folder, scene))
    nav, lat = first_paths(folder, "navfn", scene), first_paths(folder, lattice, scene)
    legs = list(nav) or list(lat)
    cols = min(5, len(legs))
    rows = math.ceil(len(legs) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(max(3.4 * cols, 7.0), 3.4 * rows + (0.6 if rows == 1 else 0)), squeeze=False)
    h, w = grid.occ.shape
    extent = (grid.ox, grid.ox + w * grid.res, grid.oy, grid.oy + h * grid.res)
    for ax, leg in zip(axes.ravel(), legs):
        ax.imshow(grid.occ, origin="lower", extent=extent, cmap="Greys", vmin=0, vmax=1.6, interpolation="nearest")
        xs, ys, note = [], [], []
        for name, paths, color in (("NavFn", nav, COLORS["navfn"]), (lattice, lat, COLORS["lattice"])):
            p = paths.get(leg)
            if p is None or not p["ok"] or not p.get("poses"):
                note.append(f"{name}: no path")
                continue
            q = np.array(p["poses"])
            ax.plot(q[:, 0], q[:, 1], color=color, lw=1.6, label=name)
            xs += [q[:, 0].min(), q[:, 0].max()]
            ys += [q[:, 1].min(), q[:, 1].max()]
        ref = nav.get(leg) or lat.get(leg)
        (sx, sy, syaw), (gx, gy, gyaw) = ref["start"], ref["goal"]
        for x, y, yaw, mk in ((sx, sy, syaw, "o"), (gx, gy, gyaw, "s")):
            ax.plot(x, y, mk, color="black", ms=4)
            ax.arrow(x, y, 0.05 * math.cos(yaw), 0.05 * math.sin(yaw), color="black", width=0.002, head_width=0.012)
        xs += [sx, gx]
        ys += [sy, gy]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        half = max(max(xs) - min(xs), max(ys) - min(ys)) / 2 + MARGIN
        ax.set_xlim(cx - half, cx + half)
        ax.set_ylim(cy - half, cy + half)
        ax.set_aspect("equal")
        ax.set_title(leg + (" (" + ", ".join(note) + ")" if note else ""), fontsize=8)
        ax.tick_params(labelsize=6)
    for ax in axes.ravel()[len(legs):]:
        ax.axis("off")
    handles = [plt.Line2D([], [], color=COLORS["navfn"], lw=1.6), plt.Line2D([], [], color=COLORS["lattice"], lw=1.6)]
    fig.legend(handles, ["NavFn", lattice], loc="upper right", fontsize=9)
    fig.suptitle(f"D2 paths, scene {scene} (circle = start, square = goal, arrow = heading sent)", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out = folder / f"paths_{scene}.png"
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out


def main() -> int:
    folder = Path(sys.argv[1])
    lattice = sys.argv[2] if len(sys.argv) > 2 else "L1"
    for scene in ("map", "cart_side", "cart_aisle"):
        print(draw(folder, scene, lattice))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
