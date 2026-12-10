"""판마다 첫 계획 직전 전역 costmap에 카트가 있었는지와 첫 길(가운데/남쪽)을 나란히 적는다(기준 11.10절 판 덧붙임 관찰).

  source /opt/ros/jazzy/setup.bash
  python3 cart_at_first_plan.py --cells D_hall_f D_hall_rpp --out DIR"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blocked_cause as bc  # noqa: E402
import keeper_start as ks  # noqa: E402


def cart_cells(g, cart):
    """칸 중심이 카트 상자 안인 칸 가운데 장애물(100) 칸 수(상자 끝에 걸친 진열대 칸은 빼려고 중심으로 셈)."""
    cx, cy, sx, sy = cart
    n = 0
    mx0, my0 = g.cell(cx - sx / 2, cy - sy / 2)
    mx1, my1 = g.cell(cx + sx / 2, cy + sy / 2)
    for my in range(my0, my1 + 1):
        for mx in range(mx0, mx1 + 1):
            x, y = g.center(mx, my)
            if abs(x - cx) <= sx / 2 and abs(y - cy) <= sy / 2:
                n += g.value_cell((mx, my)) >= bc.LETHAL
    return n


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=ks.SIM)
    ap.add_argument("--cells", nargs="+", default=["D_hall_f", "D_hall_rpp"])
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    m = ks.va.sa.mt_cfg(bc.SCENE)["movers"][ks.placed(bc.SCENE)[0]]
    cart = (m.path[0][0], m.path[0][1], m.size[0], m.size[1])
    L = ["| 칸 | 판 | 첫 계획 직전 costmap 시각 s | 그때 카트 칸 장애물 수 | 다음 costmap s : 장애물 수 | 첫 길(카트까지 m) |",
         "|---|---|---|---|---|---|"]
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
            row = {"cell": cell, "run": rec["repeat"], "g0_t": round(g0.t - t0, 2), "cart_at_g0": cart_cells(g0, cart),
                   "next": None if nxt is None else [round(nxt.t - t0, 2), cart_cells(nxt, cart)],
                   "first_lane": lane, "first_cart_m": None if near is None else round(near, 3)}
            out.append(row)
            L.append(f"| {cell} | {row['run']} | {row['g0_t']} | {row['cart_at_g0']} | "
                     f"{'-' if nxt is None else str(row['next'][0]) + ' : ' + str(row['next'][1])} | "
                     f"{lane}({row['first_cart_m']}) |")
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "cart_at_first_plan.md").write_text("\n".join(["# 첫 계획 직전 costmap의 카트와 첫 길", "", *L, ""]), encoding="utf-8")
    (a.out / "cart_at_first_plan.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
