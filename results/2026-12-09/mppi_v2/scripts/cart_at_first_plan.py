"""판마다 첫 계획 직전 전역 costmap에 카트가 있었는지와 첫 길(가운데/남쪽)을 나란히 적는다(기준 11.10절 판 덧붙임 관찰).

  source /opt/ros/jazzy/setup.bash
  python3 cart_at_first_plan.py --cells D_hall_f D_hall_rpp --out DIR"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blocked_cause as bc  # noqa: E402
import keeper_start as ks  # noqa: E402


def span(g, x0, y0, x1, y1):
    """(x0, y0)~(x1, y1)을 덮는 칸 번호 범위, costmap 안으로 자름."""
    def idx(x, y):
        mx = min(max(math.floor((x - g.ox) / g.res), 0), g.w - 1)
        my = min(max(math.floor((y - g.oy) / g.res), 0), g.h - 1)
        return mx, my
    return idx(x0, y0), idx(x1, y1)


def start_dist(path, sp):
    """첫 계획 시작점과 출발 자세 거리(m). 둘 중 하나가 없으면 None."""
    if not path or not sp:
        return None
    return math.hypot(path[0][0] - sp[0], path[0][1] - sp[1])


def cart_cells(g, cart):
    """칸 중심이 카트 상자 안인 칸 가운데 장애물(100) 칸 수(상자 끝에 걸친 진열대 칸은 빼려고 중심으로 셈)."""
    cx, cy, sx, sy = cart
    n = 0
    (mx0, my0), (mx1, my1) = span(g, cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)
    for my in range(my0, my1 + 1):
        for mx in range(mx0, mx1 + 1):
            x, y = g.center(mx, my)
            if abs(x - cx) <= sx / 2 and abs(y - cy) <= sy / 2:
                n += g.value_cell((mx, my)) >= bc.LETHAL
    return n


RING_M = 0.05


def ring_cells(g, cart, r=RING_M):
    """카트 상자와 서 · 남 · 동쪽 r 안(북쪽은 진열대라 상자 끝까지), 칸 중심 기준 (장애물 수, 미지 수)."""
    cx, cy, sx, sy = cart
    leth = unk = 0
    (mx0, my0), (mx1, my1) = span(g, cx - sx / 2 - r, cy - sy / 2 - r, cx + sx / 2 + r, cy + sy / 2)
    for my in range(my0, my1 + 1):
        for mx in range(mx0, mx1 + 1):
            x, y = g.center(mx, my)
            if cx - sx / 2 - r <= x <= cx + sx / 2 + r and cy - sy / 2 - r <= y <= cy + sy / 2:
                v = g.value_cell((mx, my))
                leth += v >= bc.LETHAL
                unk += v < 0
    return leth, unk


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=ks.SIM)
    ap.add_argument("--cells", nargs="+", default=["D_hall_f", "D_hall_rpp"])
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    m = ks.va.sa.mt_cfg(bc.SCENE)["movers"][ks.placed(bc.SCENE)[0]]
    cart = (m.path[0][0], m.path[0][1], m.size[0], m.size[1])
    L = ["| 칸 | 판 | 로봇 옮김 | 첫 계획 직전 costmap 시각 s | 그때 상자 안 장애물 | 그때 상자+0.05 m 장애물 · 미지 | "
         "다음 costmap s : 상자 안 · 상자+0.05 m 장애물 | 첫 계획 시작점↔출발 자세 m | 첫 길(카트까지 m) |",
         "|---|---|---|---|---|---|---|---|---|"]
    out = []
    for cell in a.cells:
        data, _, _ = bc.read_bag(a.root / cell / bc.SCENE / "bag")
        grids = data["costmap"]
        for f in sorted((a.root / cell / "legs").glob(f"{bc.SCENE}_*.json"), key=lambda p: int(p.stem.rsplit("_", 1)[1])):
            rec = json.loads(f.read_text(encoding="utf-8"))
            t0, plans = rec["t_start"], [p for p in rec["plans"] if p[0] >= rec["t_start"]]
            g0 = bc.grid_before(grids, plans[0][0])
            nxt = next((g for g in grids if g.t > g0.t), None)
            path = plans[0][1]
            lane = ks.lane(path)
            near = min(ks.box_dist(x, y, *cart) for x, y in path) if path else None
            sp = rec.get("start_pose")
            row = {"cell": cell, "run": rec["repeat"], "replaced": rec.get("replaced"), "g0_t": round(g0.t - t0, 2),
                   "cart_at_g0": cart_cells(g0, cart), "ring_at_g0": ring_cells(g0, cart),
                   "next": None if nxt is None else [round(nxt.t - t0, 2), cart_cells(nxt, cart), ring_cells(nxt, cart)[0]],
                   "plan0_from_start_m": None if start_dist(path, sp) is None else round(start_dist(path, sp), 3),
                   "first_lane": lane, "first_cart_m": None if near is None else round(near, 3)}
            out.append(row)
            nx = row["next"]
            L.append(f"| {cell} | {row['run']} | {row['replaced']} | {row['g0_t']} | {row['cart_at_g0']} | "
                     f"{row['ring_at_g0'][0]} · {row['ring_at_g0'][1]} | "
                     f"{'-' if nx is None else f'{nx[0]} : {nx[1]} · {nx[2]}'} | {row['plan0_from_start_m']} | "
                     f"{lane}({row['first_cart_m']}) |")
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "cart_at_first_plan.md").write_text("\n".join(["# 첫 계획 직전 costmap의 카트와 첫 길", "", *L, ""]), encoding="utf-8")
    (a.out / "cart_at_first_plan.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
