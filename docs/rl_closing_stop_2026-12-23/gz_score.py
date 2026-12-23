"""Gazebo 판(tools/nav_bench의 legs/*.json)을 README.md 3절대로 센다: 사람과 닿지 않고 도착한 판, 성공, 괜히 멈춘 시간.

python gz_score.py <gz_demo.yaml> <legs 폴더> [--pair 끔=켬 ...]   --pair는 controller 이름의 쌍(기본: 이름과 이름+Stop)
"""
import argparse
import glob
import json
import math
import os
import sys
from bisect import bisect_left, bisect_right

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "nav_bench"))

import metrics  # noqa: E402
import movers as mv  # noqa: E402

STILL_MPS, NEAR_M, MOVED_M = 0.02, 0.5, 0.02
DOOR_X, BAND_Y, MEET_M = (0.95, 1.30), (0.404, 0.754), 0.15  # 11-26 작업 기록 13b절의 "만남"
GROUPS = {"once": ("l_once", "m_once"), "continuous": ("j_cross", "k_cross")}


def speed(truth: list, t: float, back_s: float) -> float:
    """t 앞 back_s 동안의 평균 속도(위치 차)."""
    at = [p for p in truth if t - back_s - 0.03 <= p[0] <= t]
    return math.dist(at[0][1:3], at[-1][1:3]) / (at[-1][0] - at[0][0]) if len(at) > 1 and at[-1][0] > at[0][0] else 0.0


def score(rec: dict, cfg: dict, body, statics) -> dict:
    t0, t1 = rec["t_start"], rec["t_end"]
    truth, track = metrics.within(rec["truth"], t0, t1), metrics.within(rec["movers"], t0, t1)
    people = [i for i, n in enumerate(rec["movers_names"]) if n.startswith("person")]
    shapes = [cfg["movers"][rec["movers_names"][i]] for i in people]
    only = [[m[0], *(m[1 + i] for i in people)] for m in track]
    gap = metrics.body_clearance(truth, body, [], shapes, only)
    hit = next((t for t, d in gap if d <= cfg["collision_m"]), None)
    walls = metrics.body_clearance(truth, body, statics, [], [])
    end = math.dist(truth[-1][1:3], (cfg["goal"]["x"], cfg["goal"]["y"]))
    ok = rec["status"] == "SUCCEEDED" and end <= cfg["arrive_m"]
    walked = any(math.dist(m[1][:2], only[0][1][:2]) > MOVED_M for m in only)
    met = False
    for (t, d), p in zip(gap, truth, strict=True):
        if d < MEET_M and DOOR_X[0] <= p[1] <= DOOR_X[1]:
            who = only[min(bisect_left([m[0] for m in only], t), len(only) - 1)][1:]
            met = met or any(BAND_Y[0] <= q[1] <= BAND_Y[1] for q in who)
    times, at = [m[0] for m in only], [p[0] for p in truth]
    still = alone = idle = 0.0
    step = 0.2  # 5 Hz로 다시 뽑아 센다
    for k in range(int((t1 - t0) / step)):
        a, b = t0 + k * step, t0 + (k + 1) * step
        pa, pb = (truth[max(0, bisect_right(at, t) - 1)] for t in (a, b))
        if math.dist(pa[1:3], pb[1:3]) / step >= STILL_MPS:
            continue
        still += step
        ma, mb = (only[max(0, bisect_right(times, t) - 1)] for t in (a, b))
        far = [(math.dist(x[:2], pa[1:3]), math.dist(y[:2], pa[1:3])) for x, y in zip(ma[1:], mb[1:], strict=True)]
        alone += step * all(d > NEAR_M for d, _ in far)
        idle += step * (not any(d <= NEAR_M and e < d - 1e-4 for d, e in far))
    return {"scenario": rec["scenario"], "controller": rec["controller"], "repeat": rec["repeat"], "status": rec["status"],
            "ok": ok, "time_s": t1 - t0, "walked": walked, "met": met, "person_min_m": min(d for _, d in gap), "hit_s": hit and hit - t0,
            "standing_at_hit": None if hit is None else speed(truth, hit, 0.2) <= STILL_MPS,
            "wall_hits": metrics.events_below(walls, cfg["collision_m"]), "still_s": still, "still_alone_s": alone, "still_idle_s": idle}


def fisher(a: int, n: int, b: int, m: int) -> float:
    """b/m이 a/n보다 이만큼 이상 클 한쪽 확률."""
    total, k = math.comb(n + m, a + b), a + b
    return sum(math.comb(m, j) * math.comb(n, k - j) for j in range(b, min(m, k) + 1) if 0 <= k - j <= n) / total


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("config")
    p.add_argument("legs")
    p.add_argument("--pair", action="append", default=[])
    p.add_argument("--only", default="", help="이 시나리오의 판만")
    args = p.parse_args()
    cfg, body, statics = mv.load(args.config), metrics.footprint(), metrics.arena_rects()
    rows = []
    for path in sorted(glob.glob(os.path.join(args.legs, args.only + "*.json"))):
        with open(path, encoding="utf-8") as f:
            rec = json.load(f)
        if any(n.startswith("person") for n in rec["movers_names"]):
            rows.append(score(rec, cfg, body, statics))
    for r in rows:
        hit = "no contact" if r["hit_s"] is None else f"contact {r['hit_s']:.1f} s {'standing' if r['standing_at_hit'] else 'moving'}"
        print(f"{r['scenario']:<8} {r['controller']:<30} {r['repeat']} {r['status'][:4]} ok {r['ok']!s:<5} {r['time_s']:5.1f} s"
              f" walked {r['walked']!s:<5} met {r['met']!s:<5} person_min {r['person_min_m']:.3f} {hit:<24} walls {r['wall_hits']}"
              f" still {r['still_s']:.1f} alone {r['still_alone_s']:.1f} idle {r['still_idle_s']:.1f}")
    names = sorted({r["controller"] for r in rows})
    pairs = [tuple(x.split("=")) for x in args.pair] or [(n, n + "Stop") for n in names if n + "Stop" in names]
    for off, on in pairs:
        for group, scenes in GROUPS.items():
            for scope in (*((s,) for s in scenes), scenes):
                side = {}
                for name in (off, on):
                    got = [r for r in rows if r["controller"] == name and r["scenario"] in scope]
                    if not got:
                        break
                    free = sum(r["ok"] and r["hit_s"] is None for r in got)
                    side[name] = (free, len(got))
                    met = [r for r in got if r["met"]]
                    t = sorted(r["time_s"] for r in got if r["ok"])
                    print(f"{group:<10} {'+'.join(scope):<16} {name:<30} contact-free arrivals {free}/{len(got)} (of met {sum(r['ok'] and r['hit_s'] is None for r in met)}/{len(met)}, person never walked {sum(not r['walked'] for r in got)})  arrived "
                          f"{sum(r['ok'] for r in got)}  person contact moving {sum(r['standing_at_hit'] is False for r in got)}"
                          f" standing {sum(r['standing_at_hit'] is True for r in got)}  other contact {sum(r['wall_hits'] > 0 for r in got)}"
                          f"  still {sum(r['still_s'] for r in got) / len(got):.1f} s, nobody near {sum(r['still_alone_s'] for r in got) / len(got):.1f} s,"
                          f" nobody coming {sum(r['still_idle_s'] for r in got) / len(got):.1f} s"
                          f"  time {t[len(t) // 2] if t else float('nan'):.1f} s")
                if len(side) == 2 and len(scope) == 2:
                    (a, n), (b, m) = side[off], side[on]
                    print(f"{group:<10} better p {fisher(a, n, b, m):.4f}  worse p {fisher(b, m, a, n):.4f}")


if __name__ == "__main__":
    main()
