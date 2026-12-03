#!/usr/bin/env python3
"""기준 H2 · H3 · H4(머리 없는 세계, 관제 clean_static_obstacle 켬). python3 headless_on.py <저장소> <출력.json>

H2: 청소 혼자, Obstacle(반지름 0.04 m)을 통로 · 넓은 곳 자리에 t0 = 0부터 끝없이, 장면마다 seed 1~10.
H3: H2와 같은 seed, 같은 seed H2 판의 첫 CLEAN_OBSTACLE + 5 s에 치움.
H4: Slip을 seed 1~5에 넣음(60 s 뒤 처음 달리는 이동). 판 상한 900 s, 첫 CLEAN_LAP_DONE에서 끝낸다.
"""
import json
import math
import re
import sys
from pathlib import Path

REPO = Path(sys.argv[1]).resolve()
for sub in ("pc/fleet_core", "sim/fake_robots"):
    sys.path.insert(0, str(REPO / sub))
from fake_robots.world import Obstacle, Slip, ZoneWorld  # noqa: E402

CLEANER = "pode3"
SPOTS = {"line": ((1.413, 0.638), {6}, {7}), "wide": ((0.375, 0.488), {1, 2}, {3})}
AT = re.compile(r"at \(([-\d.]+), ([-\d.]+)\)")
WHAT = re.compile(r"^line (\d+)\b")
LIMIT = 900.0


def play(seed, injections, stop=("CLEAN_LAP_DONE",), limit=LIMIT):
    w = ZoneWorld(layout="v7", seed=seed, robots={CLEANER: "P-1"}, orders=[], cleaners=(CLEANER,),
                  overrides={"clean_static_obstacle": True, "clean_max_laps": 1},
                  injections=injections)
    while w.t < limit:
        w.step()
        if any(e.code in stop and e.robot == CLEANER for _, e in w.events):
            break
    return [(round(t, 2), e.code, e.detail) for t, e in w.events if e.robot == CLEANER], w.t


def lines(ev, *codes):
    return {int(m.group(1)) for _, c, d in ev if c in codes and (m := WHAT.match(d))}


def box_gap(p, xy):
    return math.hypot(max(abs(p[0] - xy[0]) - 0.04, 0.0), max(abs(p[1] - xy[1]) - 0.04, 0.0))


def alerts(ev, xy):
    """(상자 알림 수, 점 없는 알림 수, 상자에서 먼 점 알림들)."""
    hit, blank, far = 0, 0, []
    for _, c, d in ev:
        if c == "CLEAN_OBSTACLE":
            m = AT.search(d)
            if not m:
                blank += 1
            elif box_gap((float(m.group(1)), float(m.group(2))), xy) <= 0.10:
                hit += 1
            else:
                far.append(d)
    return hit, blank, far


def main():
    rows = []
    for spot, (xy, must, may) in SPOTS.items():
        for seed in range(1, 11):
            ev, t = play(seed, [Obstacle(*xy, radius=0.04)])
            done, deferred = lines(ev, "CLEAN_LINE_DONE"), lines(ev, "CLEAN_LINE_DEFERRED",
                                                                    "CLEAN_LINE_SKIPPED")
            lap = next((t for t, c, _ in ev if c == "CLEAN_LAP_DONE"), None)
            hit, blank, far = alerts(ev, xy)
            false = blank + len(far)
            stuck = sum(c == "CLEAN_STUCK" for _, c, _ in ev)
            checks = {"deferred": must <= deferred, "others_done": set(range(14)) - must - may <= done,
                      "box_alerts_ge_1": hit >= 1, "false_alerts_0": false == 0, "stuck_0": stuck == 0,
                      "lap_in_900s": lap is not None and lap <= LIMIT}
            rows.append({"h": "H2", "spot": spot, "seed": seed, "pass": all(checks.values()),
                         "checks": checks, "lap_s": lap, "done": sorted(done),
                         "deferred": sorted(deferred), "alerts": hit, "false": false,
                         "false_no_point": blank, "false_far": far})
            first = next((t for t, c, _ in ev if c == "CLEAN_OBSTACLE"), None)
            if first is None:
                rows.append({"h": "H3", "spot": spot, "seed": seed, "pass": False,
                             "why": "no CLEAN_OBSTACLE in H2"})
                continue
            ev3, _ = play(seed, [Obstacle(*xy, radius=0.04, t1=first + 5.0)])
            done3 = lines(ev3, "CLEAN_LINE_DONE")
            stuck3 = sum(c == "CLEAN_STUCK" for _, c, _ in ev3)
            lap3 = next((t for t, c, _ in ev3 if c == "CLEAN_LAP_DONE"), None)
            checks3 = {"all_14_done": set(range(14)) <= done3, "stuck_0": stuck3 == 0,
                       "lap_done": lap3 is not None}
            rows.append({"h": "H3", "spot": spot, "seed": seed, "pass": all(checks3.values()),
                         "checks": checks3, "removed_at": first + 5.0, "lap_s": lap3,
                         "done": sorted(done3)})
    for seed in range(1, 6):
        ev, t = play(seed, [Slip(CLEANER, 60.0)], stop=(), limit=300.0)
        np_t = next((t for t, c, _ in ev if c == "CLEAN_NO_PROGRESS"), None)
        leg = next((d.split(":")[0] for t, c, d in ev if c == "CLEAN_NO_PROGRESS"), "")
        after = [c for t, c, _ in ev if np_t is not None and t > np_t]
        counted = [d for t, c, d in ev if c in ("CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE")
                   and np_t is not None and t >= np_t and d.startswith(leg)]
        checks = {"no_progress_1": sum(c == "CLEAN_NO_PROGRESS" for _, c, _ in ev) == 1,
                  "leg_not_counted": not counted, "no_sent_after": "CLEAN_SENT" not in after}
        rows.append({"h": "H4", "seed": seed, "pass": all(checks.values()), "checks": checks,
                     "no_progress_at": np_t, "leg": leg, "events_after": after[:10]})
    Path(sys.argv[2]).write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    for h in ("H2", "H3", "H4"):
        mine = [r for r in rows if r["h"] == h]
        print(h, f"{sum(r['pass'] for r in mine)}/{len(mine)} pass",
              [f"{r.get('spot', '')}{r['seed']}" for r in mine if not r["pass"]])


if __name__ == "__main__":
    main()
