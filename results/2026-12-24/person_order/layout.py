#!/usr/bin/env python3
"""주문 판 상자 자리. layout.py <판 번호>  그 판의 상자 yaml을 찍는다
layout.py --check              모든 판에서 두 통로 · 마당의 빈 폭, 정해진 길 · 지점까지 거리를 재고, 안 맞으면 1로 끝낸다"""
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DATA = yaml.safe_load((HERE / "obstacles.yaml").read_text(encoding="utf-8"))


def pick(run):
    """판 번호의 상자 자리. 표에 없는 번호는 밀지 않은 자리(도구 확인 판)."""
    moved = DATA["shift_m"].get(int(run), {})
    boxes = {n: [round(c + d, 3) for c, d in zip(at, moved.get(n, (0.0, 0.0)), strict=True)]
             for n, at in DATA["boxes"].items()}
    return {"size_m": DATA["size_m"], "boxes": boxes}


def check():
    sys.path.insert(0, str(ROOT / "tools/nav_bench"))
    import metrics as mt
    import movers as mv
    fleet = yaml.safe_load((ROOT / "pc/fleet_core/fleet_core/data/fleet_map_v7.yaml").read_text(encoding="utf-8"))
    nodes = {n: (v["x"], v["y"]) for n, v in fleet["nodes"].items()}
    nodes.update({"P-1": (0.12, 0.103), "P-2": (0.38, 0.103), "P-3": (0.64, 0.103),
                  "W": (1.887, 0.495), "O": (0.213, 0.887), "W_F": (1.83, 0.465), "O_F": (0.285, 0.887)})
    paths = {n: [nodes[p] if isinstance(p, str) else tuple(p) for p in v["points"]]
             for n, v in fleet["paths"].items()}
    statics, (lx, ly) = mt.arena_rects(), DATA["size_m"][:2]
    need, step, bad = 0.06, 0.01, 0  # 몸 반폭 5.6 cm + 격자 한 칸 아래
    regions = {"middle": (0.60, 0.404, 1.70, 0.754), "south": (0.50, 0.0, 1.66, 0.364),
               "yard": (0.0, 0.18, 0.70, 0.70)}
    ends = {"middle": ((0.62, 0.58), (1.645, 0.55)), "south": (nodes["E-3"], nodes["Q2"]),
            "yard": (nodes["O_IN"], nodes["E-2"])}
    for run in [0, *DATA["shift_m"]]:
        boxes = {n: mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2) for n, (x, y) in pick(run)["boxes"].items()}
        solid, out = statics + list(boxes.values()), []
        def free(x, y):
            return min(mv.poly_dist([(x, y), (x, y)], r) for r in solid)
        for name, (x0, y0, x1, y1) in regions.items():
            grid = {(i, j): free(i * step, j * step) for i in range(round(x0 / step), round(x1 / step) + 1)
                    for j in range(round(y0 / step), round(y1 / step) + 1)}
            a, b = [(round(p[0] / step), round(p[1] / step)) for p in ends[name]]
            # 가장 넓은 길의 좁은 곳: 넓은 칸부터 채워 두 끝이 이어지는 순간의 값
            group = {}
            def root(c):
                while group[c] != c:
                    c = group[c]
                return c
            width = 0.0
            for c in sorted(grid, key=grid.get, reverse=True):
                group[c] = c
                for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    n = (c[0] + d[0], c[1] + d[1])
                    if n in group:
                        group[root(n)] = root(c)
                if a in group and b in group and root(a) == root(b):
                    width = grid[c]
                    break
            out.append(f"{name} 중심에서 {width * 100:.1f} cm")
            bad += width < need
        near = min((mv.poly_dist([a, b], r), n, p) for n, r in boxes.items() for p, pts in paths.items()
                   for a, b in zip(pts, pts[1:], strict=False))
        node = min((mv.poly_dist([at, at], r), n, p) for n, r in boxes.items() for p, at in nodes.items() if p != "GAP_S")
        top = max(y + ly / 2 for n, (x, y) in pick(run)["boxes"].items() if n.startswith("middle"))
        bad += near[0] <= 0.085 or node[0] <= 0.085 or top > 0.714
        print(f"판 {run or '밀지 않음'}: " + ", ".join(out) + f" | 정해진 길까지 최소 {near[0] * 100:.1f} cm({near[1]} - {near[2]})"
              f", 지점까지 최소 {node[0] * 100:.1f} cm({node[1]} - {node[2]}) | 가운데 상자 북쪽 끝 y {top:.3f}(한계 0.714)")
    return bad


if __name__ == "__main__":
    if sys.argv[1] == "--check":
        sys.exit(1 if check() else 0)
    print(yaml.safe_dump(pick(sys.argv[1]), default_flow_style=None, sort_keys=False), end="")
