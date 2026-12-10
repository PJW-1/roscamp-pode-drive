"""V4s_hall 출발 직후 keeper 길 바꿈 기록(사용자 12-10 18시 지시, Gazebo 없이 있는 기록만).

  python3 keeper_start.py --out DIR

판마다: 첫 지킨 길의 통로와 카트까지 거리, 출발 뒤 START_S 안의 길 바꿈(시각 · 방향 · 로봇 자세),
판단 기록이 있으면 막힌 점(x, y, cost)과 그 점에서 가장 가까운 것(카트 · 진열대 · 벽)과의 거리.
RPP 칸(V4s_hall)은 판단 기록이 없어 지킨 길(plan_kept) 바뀜만 본다."""
import argparse
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402
import v2_cause as vc  # noqa: E402

mt = va.sa.mt
SIM = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "sim"
CELLS = [("V4s_hall", va.RPP, "RPP"), ("V4s_hall_e", va.BASE + "_A3_e", "A3e"),
         ("V4s_hall_f", va.BASE + "_A3_e_f", "A3f")]
START_S = 6.0  # 출발 직후로 보는 창(s)
INSCRIBED_M = 0.07  # global costmap 발자국 0.06 + padding 0.01
RES_M = 0.025
NEAR_M = INSCRIBED_M + 1.5 * RES_M  # cost ≥ 99 칸이 장애물 칸에서 떨어질 수 있는 거리(칸 반올림 포함)
BLOCK_RE = re.compile(r"blocked at \(([-\d.]+), ([-\d.]+)\) (cost (\d+)|outside the costmap)")


def south(path):
    """통로 = 0.6 < x < 1.6 점의 최소 y < 0.364이면 남쪽(v2_cause와 같은 정의)."""
    ys = [p[1] for p in path if 0.6 < p[0] < 1.6]
    return None if not ys else min(ys) < 0.364


def lane(path):
    s = south(path)
    return "?" if s is None else ("남쪽" if s else "가운데")


def box_dist(x, y, cx, cy, sx, sy):
    dx = max(abs(x - cx) - sx / 2, 0.0)
    dy = max(abs(y - cy) - sy / 2, 0.0)
    return math.hypot(dx, dy)


def rect_dist(x, y, poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return box_dist(x, y, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys))


def placed(scen):
    """그 장면에 실제로 놓이는 카트 이름(장면 파일 scenarios)."""
    cfg = va.sa.mt_cfg(scen)
    return [n for n in cfg["scenarios"].get(scen, []) if n in cfg["movers"]]


def things(scen):
    cfg = va.sa.mt_cfg(scen)
    out = [(name, (lambda m: (lambda x, y: box_dist(x, y, m.path[0][0], m.path[0][1], m.size[0], m.size[1])))(m))
           for name, m in cfg["movers"].items() if name in placed(scen)]
    for i, poly in enumerate(mt.arena_rects()):
        out.append(("벽" if i < 4 else f"진열대{i - 4}", (lambda q: (lambda x, y: rect_dist(x, y, q)))(poly)))
    return out


def nearest(x, y, objs):
    return min(((name, f(x, y)) for name, f in objs), key=lambda t: t[1])


def path_clear(path, objs, names):
    """길 점들에서 이름이 names인 것까지의 최소 거리."""
    return min((f(p[0], p[1]) for p in path for name, f in objs if name in names), default=None)


def pose_at(truth, t):
    p = min(truth, key=lambda q: abs(q[0] - t))
    return p[1], p[2], math.degrees(p[3])


def one_leg(rec, decs, objs, carts):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    kept = [(t, p) for t, p in rec.get("kept", []) if t0 - 0.5 <= t <= t1]
    tr_len = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(truth, truth[1:]))
    first = kept[0][1] if kept else []
    row = {"time_s": round(t1 - t0, 1), "len_m": round(tr_len, 2), "final": "긴 길" if tr_len > 1.45 else "짧은 길",
           "first_lane": lane(first), "first_cart_m": None if not first else round(path_clear(first, objs, carts), 3),
           "turn_s": round(mt.time_split(mt.within(rec.get("cmd") or [], t0, t1), t0, t1,
                                         va.sa.mt_cfg(rec["scenario"])["turn_wz"])["turn_s"], 2)}
    # 지킨 길 통로 바뀜(출발 뒤 START_S 안)
    sw, prev = [], lane(first)
    for t, p in kept[1:]:
        ln = lane(p)
        if ln != prev and ln != "?" and t - t0 <= START_S:
            x, y, yaw = pose_at(truth, t)
            sw.append({"t": round(t - t0, 1), "from": prev, "to": ln, "pose": [round(x, 2), round(y, 2), round(yaw)]})
        if ln != "?":
            prev = ln
    row["lane_switches"] = sw
    # 출발점을 떠난 시각(참값이 0.05 m 넘게 움직임)과 그때까지 계획기가 낸 길
    s0 = truth[0][1:3]
    leave = next((q[0] for q in truth if math.dist(q[1:3], s0) > 0.05), t1) - t0
    row["leave_s"] = round(leave, 1)
    row["plans"] = [[round(t - t0, 1), lane(p), round(path_clear(p, objs, carts), 3)]
                    for t, p in rec.get("plans", []) if t0 - 0.5 <= t <= t0 + leave]
    # 판단 기록(있으면)
    if decs is None:
        row["decisions"] = None
        return row
    blocks = []
    for t, d in vc.split_decisions(decs, t0, t1):
        if d.get("verdict") != "blocked":
            continue
        m = BLOCK_RE.search(d.get("why") or "")
        x, y, yaw = pose_at(truth, t)
        b = {"t": round(t - t0, 1), "robot": [round(x, 2), round(y, 2), round(yaw)]}
        if m:
            bx, by = float(m.group(1)), float(m.group(2))
            name, dist = nearest(bx, by, objs)
            b.update(at=[bx, by], cost=None if m.group(4) is None else int(m.group(4)), near=name,
                     near_m=round(dist, 3), robot_m=round(math.dist((bx, by), (x, y)), 3))
        blocks.append(b)
    row["decisions"] = blocks
    return row


def fmt_row(lab, k, r):
    sw = "; ".join(f"{s['t']} s {s['from']}→{s['to']} (로봇 {s['pose'][0]}, {s['pose'][1]}, {s['pose'][2]}°)"
                   for s in r["lane_switches"]) or "없음"
    if r["decisions"] is None:
        bl = "기록 없음"
    elif not r["decisions"]:
        bl = "없음"
    else:
        bl = "; ".join(f"{b['t']} s ({b['at'][0]:.2f}, {b['at'][1]:.2f}) cost {b['cost']} → {b['near']} {b['near_m']:.3f} m"
                       f", 로봇에서 {b['robot_m']:.2f} m" if "at" in b else f"{b['t']} s (점 못 읽음)"
                       for b in r["decisions"])
    pl = " ".join(f"{t}:{ln}({g:.3f})" for t, ln, g in r["plans"])
    return (f"| {lab} | {k} | {r['leave_s']} | {pl} | {sw} | {bl} | {r['final']} ({r['len_m']} m) | {r['turn_s']} |")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=SIM)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    objs = things("v4s_hall")
    carts = set(placed("v4s_hall"))
    res = {}
    L = ["| 후보 | 판 | 출발점을 떠난 시각 s | 그때까지 계획기 길: 시각 s:통로(카트까지 최소 m) | 출발 6 s 안 지킨 길 통로 바뀜 | keeper 막힘 판단(점 → 가장 가까운 것) | 끝난 길 | 회전 s |",
         "|---|---|---|---|---|---|---|---|"]
    for cell, ctl, lab in CELLS:
        raw = vc.read_bag_decisions(a.root / cell / "v4s_hall" / "bag")
        decs = None if raw is None else vc.parse_decisions(raw)
        rows = {}
        for f in sorted((a.root / cell / "legs").glob(f"v4s_hall_{ctl}_*.json"), key=lambda p: int(p.stem.rsplit("_", 1)[1])):
            rec = json.loads(f.read_text(encoding="utf-8"))
            k = rec["repeat"]
            rows[k] = one_leg(rec, decs, objs, carts)
            L.append(fmt_row(lab, k, rows[k]))
        res[lab] = rows
    a.out.mkdir(parents=True, exist_ok=True)
    note = (f"막힘 점의 '가장 가까운 것'은 V4s_hall에 놓이는 카트 상자({', '.join(sorted(carts))}: (0.85, 0.684), "
            f"0.12 × 0.10 m)와 지도 진열대 · 벽 중 표면까지 가장 가까운 것이다. cost ≥ 99 칸은 장애물 칸에서 inscribed "
            f"{INSCRIBED_M} m(+ 칸 반올림) 안이므로, {NEAR_M:.3f} m 안이면 그것이 막은 것으로 본다. "
            "계획기 길은 구간 기록의 plans(/plan), 지킨 길은 kept(/plan_kept)이고, 통로는 0.6 < x < 1.6 점의 최소 y < 0.364면 남쪽이다. "
            "'카트까지 최소'는 길 점에서 카트 상자 표면까지의 가장 짧은 거리다.")
    (a.out / "keeper_start.md").write_text("\n".join(["# V4s_hall 출발 직후 keeper 길 바꿈", "", note, "", *L, ""]),
                                           encoding="utf-8")
    (a.out / "keeper_start.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(L))


if __name__ == "__main__":
    sys.exit(main())
