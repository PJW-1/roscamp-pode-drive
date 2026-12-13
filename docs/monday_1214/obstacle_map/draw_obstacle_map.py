"""Draw the v7 "where may a demo obstacle go" map for the 12-14 field demo.

Reads the map, the keepout mask and the cleaning plan from a checkout of the Monday code
(release/demo-1214b) and draws, to scale:
  - keepout (Nav2 keepout mask of the real kit, tools/real_pode/maps/arena_v7_keepout.pgm)
  - fixed paths (FollowPath / FollowPathReverse edges; collision check is off on the real kit)
  - Nav2 goal links (only the end points are fixed; the planner picks the path)
  - the cleaner's lines and transits (coverage.make_plan, the plan the fleet manager builds at run time)
  - the tested obstacle spots

Usage (from any directory):
  python draw_obstacle_map.py --tree C:/Users/pjw/ros2camp/wt/rel-read
It writes obstacle_map_v7.png next to this script and prints the checks the md quotes.
"""
from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE / "obstacle_map_v7.png"
BODY_R = 0.085  # fleet_params_real.yaml footprint_radius_m
RES = 0.005  # classification grid (m)

# Monday settings (demo_1214.conf, user decisions 12-13): dock_front false, edge lap off
DOCK_FRONT = False

# Tested obstacle spots (results/2026-12-13/clean_avoid_skip/README.md 1.3, Gazebo, cleaner alone)
TESTED = [
    ("s2 cart", (1.413, 0.638), (0.12, 0.10), "line 6"),
    ("s1b box", (0.375, 0.4875), (0.08, 0.08), "line 2"),
    ("s3 board", (0.49, 0.28), (0.12, 0.08), "line 0"),
]
NOT_MONDAY = {"s3 board"}  # its west edge is inside the E-2 -> P-2 body sweep (see the printed check)

COL = {
    "keepout": "#7f7f7f",
    "fixed": "#d62728",
    "fixed_unused": "#f4a6a6",
    "nav": "#1f77b4",
    "clean": "#2ca02c",
    "transit": "#98df8a",
    "shelf": "#4d3b2a",
    "free": "#eaf2fb",
    "tested": "#ff7f0e",
}


def seg_dist(p, a, b) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def poly_dist(p, pts) -> float:
    return min(seg_dist(p, a, b) for a, b in zip(pts, pts[1:], strict=False))


def rect_dist(p, r) -> float:
    dx = max(r[0] - p[0], 0.0, p[0] - r[2])
    dy = max(r[1] - p[1], 0.0, p[1] - r[3])
    return math.hypot(dx, dy)


def poly_poly_dist(p1, p2, step=0.005) -> float:
    best = math.inf
    for a, b in zip(p1, p1[1:], strict=False):
        n = max(1, int(math.dist(a, b) / step))
        for i in range(n + 1):
            t = i / n
            q = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            best = min(best, poly_dist(q, p2))
    return best


def band(xs, ys, pts, half) -> np.ndarray:
    """Grid cells whose centre is within half of polyline pts."""
    out = np.zeros(xs.shape, bool)
    for a, b in zip(pts, pts[1:], strict=False):
        ax, ay = a
        dx, dy = b[0] - ax, b[1] - ay
        L2 = dx * dx + dy * dy
        t = np.zeros_like(xs) if L2 == 0 else np.clip(((xs - ax) * dx + (ys - ay) * dy) / L2, 0, 1)
        out |= np.hypot(xs - ax - t * dx, ys - ay - t * dy) <= half
    return out


def read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    words, pos = [], 0
    while len(words) < 4:
        end = data.index(b"\n", pos)
        line = data[pos:end].split(b"#")[0]
        words += line.split()
        pos = end + 1
    w, h = int(words[1]), int(words[2])
    return np.frombuffer(data[pos:pos + w * h], np.uint8).reshape(h, w)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tree", required=True, help="checkout of release/demo-1214b")
    args = ap.parse_args()
    tree = Path(args.tree).resolve()
    sys.path.insert(0, str(tree / "pc" / "fleet_core"))
    from fleet_core import coverage
    from fleet_core.fleet_map import FOLLOW_PATH, NAV_GOAL, RETREAT, load_fleet_map
    from fleet_core.fleet_map.keepout import keepout_rects, mask

    head = subprocess.run(["git", "-C", str(tree), "log", "-1", "--format=%h %s"],
                          capture_output=True, text=True).stdout.strip()
    print(f"tree: {tree} @ {head}")
    site = load_fleet_map("v7")
    x0, y0, x1, y1 = site.bounds()

    # ---- keepout: the real kit mask, checked against what fleet_core would make ----
    kyaml = yaml.safe_load((tree / "tools/real_pode/maps/arena_v7_keepout.yaml").read_text(encoding="utf-8"))
    kres, korg = float(kyaml["resolution"]), kyaml["origin"]
    pgm = read_pgm(tree / "tools/real_pode/maps" / kyaml["image"])
    kgrid = (pgm < 128)[::-1]  # row 0 = lowest y
    made = np.array(mask(site, pgm.shape[1], pgm.shape[0], kres, korg))
    print(f"keepout mask: {kgrid.sum()} closed cells in the kit pgm, "
          f"{int((kgrid != made).sum())} cells differ from fleet_core keepout.mask()")
    strip_rects = keepout_rects(site, 0.0)

    # ---- edges ----
    edges = list(site.edges())
    front_only = site.front_only
    fixed, fixed_unused, nav = [], [], []
    seen_nav = set()
    for e in edges:
        if e.mode in (FOLLOW_PATH, RETREAT):
            unused = not DOCK_FRONT and (e.a in front_only or e.b in front_only)
            (fixed_unused if unused else fixed).append(e)
        elif e.mode == NAV_GOAL:
            key = frozenset((e.a, e.b))
            if key not in seen_nav:
                seen_nav.add(key)
                nav.append(e)
    print("Monday fixed paths:", ", ".join(f"{e.a}->{e.b} ({e.path}, {e.mode})" for e in fixed))
    print("not used Monday (dock_front false):",
          ", ".join(f"{e.a}->{e.b} ({e.path})" for e in fixed_unused))

    # ---- cleaning plan, as the fleet manager builds it (cleaning.py CleanPlan) ----
    plan = coverage.make_plan(site, coverage.Params(edge_corner_radius_m=0.0))
    lines = [(a, b) for a, b, _ in plan.lines]
    transits = [pts for _, _, pts in plan.transits]
    cov = yaml.safe_load((tree / "pc/fleet_core/fleet_core/data/coverage_v7.yaml").read_text(
        encoding="utf-8"))
    diff = max(max(math.dist(a, tuple(c["start"])), math.dist(b, tuple(c["end"])))
               for (a, b), c in zip(lines, cov["lines"], strict=True))
    print(f"clean lines: {len(lines)} from make_plan, max end-point difference to coverage_v7.yaml "
          f"{diff:.4f} m")

    # ---- crossings ----
    print("fixed path vs clean line/transit, closest centre distance < 2 x body radius:")
    for e in fixed:
        for k, (a, b) in enumerate(lines):
            d = poly_poly_dist(list(e.points), [a, b])
            if d < 2 * BODY_R:
                print(f"  {e.a}->{e.b} vs line {k}: {d:.3f} m")
        for k, pts in enumerate(transits):
            if len(pts) < 2:
                continue
            d = poly_poly_dist(list(e.points), pts)
            if d < 2 * BODY_R:
                print(f"  {e.a}->{e.b} vs transit {k}: {d:.3f} m")
    print("Nav2 goal link (straight chord, the planner path differs) crossing a clean line:")
    for e in nav:
        hit = [k for k, (a, b) in enumerate(lines)
               if poly_poly_dist(list(e.points), [a, b]) < 1e-3]
        if hit:
            print(f"  {e.a}<->{e.b}: lines {hit}")

    # ---- tested spots ----
    print("tested spots (centre): distance to nearest Monday fixed path, keepout rect, nav chord")
    for name, c, size, line in TESTED:
        dfix = min((poly_dist(c, list(e.points)), f"{e.a}->{e.b}") for e in fixed)
        dko = min(rect_dist(c, r) for r in strip_rects)
        dnav = min((poly_dist(c, list(e.points)), f"{e.a}<->{e.b}") for e in nav)
        print(f"  {name} {c} {size} {line}: fixed {dfix[0]:.3f} m ({dfix[1]}), "
              f"keepout {dko:.3f} m, nav chord {dnav[0]:.3f} m ({dnav[1]})")

    # ---- classification grid ----
    xs, ys = np.meshgrid(np.arange(x0 + RES / 2, x1, RES), np.arange(y0 + RES / 2, y1, RES))
    ki = np.clip(((xs - korg[0]) / kres).astype(int), 0, kgrid.shape[1] - 1)
    kj = np.clip(((ys - korg[1]) / kres).astype(int), 0, kgrid.shape[0] - 1)
    keep = kgrid[kj, ki]
    shelf = np.zeros(xs.shape, bool)
    for r in site.shelves:
        shelf |= (xs >= r[0]) & (xs <= r[2]) & (ys >= r[1]) & (ys <= r[3])
    fixband = np.zeros(xs.shape, bool)
    for e in fixed:
        fixband |= band(xs, ys, list(e.points), BODY_R)
    cleanband = np.zeros(xs.shape, bool)
    for a, b in lines:
        cleanband |= band(xs, ys, [a, b], BODY_R)
    img = np.ones((*xs.shape, 3))
    def paint(sel, hexcol, alpha=1.0):
        rgb = np.array(matplotlib.colors.to_rgb(hexcol))
        img[sel] = img[sel] * (1 - alpha) + rgb * alpha
    paint(~shelf, COL["free"])
    paint(cleanband & ~keep & ~fixband, COL["clean"], 0.30)
    paint(fixband & ~keep, COL["fixed"], 0.35)
    paint(keep, COL["keepout"], 0.55)
    paint(shelf, COL["shelf"])

    fig, ax = plt.subplots(figsize=(16, 9.2), dpi=110)
    ax.imshow(img, origin="lower", extent=(x0, x1, y0, y1), interpolation="nearest")
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, lw=3, ec="black"))
    for pts in transits:
        if len(pts) >= 2:
            ax.plot(*zip(*pts, strict=True), color=COL["transit"], lw=1.2, ls=(0, (2, 2)))
    for k, (a, b) in enumerate(lines):
        ax.annotate("", b, a, arrowprops=dict(arrowstyle="-|>", color=COL["clean"], lw=2))
        mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        ax.text(mx, my + 0.012, f"L{k}", color="#145a14", fontsize=8, ha="center", weight="bold")
    for e in nav:
        ax.plot(*zip(*e.points, strict=True), color=COL["nav"], lw=1.3, ls=(0, (6, 4)))
    for e in fixed_unused:
        ax.plot(*zip(*e.points, strict=True), color=COL["fixed_unused"], lw=1.5, ls=(0, (1, 2)))
    for e in fixed:
        pts = list(e.points)
        ax.plot(*zip(*pts, strict=True), color=COL["fixed"], lw=2.2)
        ax.annotate("", pts[-1], pts[-2],
                    arrowprops=dict(arrowstyle="-|>", color=COL["fixed"], lw=2.2))
    for name, n in site.nodes.items():
        ax.plot(n.x, n.y, "o", ms=4, color="black")
        ax.text(n.x + 0.008, n.y + 0.008, name, fontsize=8.5, weight="bold",
                bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.7))
    for name, c, (w, h), line in TESTED:
        bad = name in NOT_MONDAY
        ax.add_patch(Rectangle((c[0] - w / 2, c[1] - h / 2), w, h, fc=COL["tested"], ec="black",
                               lw=1.2, alpha=0.9, hatch="xx" if bad else None))
        note = "\nNOT for Monday" if bad else ""
        ax.text(c[0] + w / 2 + 0.01, c[1], f"{name}\n({c[0]}, {c[1]}){note}", fontsize=8, va="center",
                color="#8a3c00", weight="bold",
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))
    ax.set_xlim(x0 - 0.02, x1 + 0.02)
    ax.set_ylim(y0 - 0.02, y1 + 0.02)
    ax.set_aspect("equal")
    ax.set_xticks(np.arange(0, 2.0, 0.1))
    ax.set_yticks(np.arange(0, 1.0, 0.1))
    ax.grid(True, lw=0.3, color="#bbbbbb")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"v7 arena, where a demo obstacle may go (Monday 12-14 settings) - code {head.split()[0]}\n"
                 "ASSUMES clean_avoid merged and ON, and CLEAN_EDGE_EVERY=0. If either is missing, "
                 "put NO obstacle on cleaning lines either.", color="black")
    legend = [
        Patch(fc=COL["keepout"], alpha=0.55, label="keepout mask (Nav2 may not plan) - NO obstacle"),
        Patch(fc=COL["fixed"], alpha=0.35,
              label="fixed path, robot body sweep +-0.085 m, collision check OFF - NO obstacle"),
        plt.Line2D([], [], color=COL["fixed_unused"], ls=(0, (1, 2)), lw=1.5,
                   label="fixed path not used Monday (dock_front false) - keep clear anyway"),
        Patch(fc=COL["clean"], alpha=0.30,
              label="cleaning line L0-L13, body sweep - YES with condition (clean_avoid stops, skips)"),
        plt.Line2D([], [], color=COL["transit"], ls=(0, (2, 2)), lw=1.2,
                   label="cleaner transit between lines (approximate, run-time A*)"),
        plt.Line2D([], [], color=COL["nav"], ls=(0, (6, 4)), lw=1.3,
                   label="Nav2 goal link (straight chord only; planner chooses the real path)"),
        Patch(fc=COL["free"], label="free floor (HALL), Nav2 drives around obstacles"),
        Patch(fc=COL["shelf"], label="shelf / bay partition"),
        Patch(fc=COL["tested"], ec="black", label="Gazebo-tested obstacle spot (cleaner alone)"),
    ]
    ax.legend(handles=legend, loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=2,
              fontsize=9, frameon=False)
    fig.tight_layout()
    fig.savefig(OUT, bbox_inches="tight")
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
