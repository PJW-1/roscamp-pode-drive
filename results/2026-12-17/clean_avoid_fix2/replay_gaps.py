#!/usr/bin/env python3
"""실물 판 기록 되짚기: 청소 로봇이 달리던 순간마다 그때의 비용 지도를 진짜 관제 코드에 넣어 앞 막힘 검사를 다시 한다.

    python3 results/2026-12-17/clean_avoid_fix2/replay_gaps.py > results/2026-12-17/clean_avoid_fix2/replay_gaps.txt

줄 다리(와 비키기 다리)마다 스위치 끔 · 항목별 켬 · 모두 켬에서 막힘으로 보는지 세고, 새로 막힘이 된 다리의 자리와 실제 결과를 적는다.
가장자리 다리는 실물에서 달린 적이 없어, 계획된 네 다리를 지도마다 통째로 검사해 막힘으로 보는 지도 수만 센다.
"""
import json
import math
import re
import sys
import time
from collections import Counter
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "pc/fleet_core"), str(ROOT / "pc/fleet_core/test")]
from fleet_core.common.params import CLEAN_AVOID_MORE, load_params  # noqa: E402
from fleet_core.traffic.zone.clean_avoid import LethalMap  # noqa: E402
from test_zone_cleaning import CLEANER_NAME, World  # noqa: E402

# 어제의 replay_watch.txt와 같은 실물 판 13개
RUNS = ["1216_fix1", "1216_na6", "1216_na5", "1216_na4", "1216_na3", "1214_s3", "1214_s3r", "1214_s4_ca2", "1214_s5_a3g",
        "1214_s5_rpp", "1214_s5_rpp2", "1214_s7_a3g", "1214_s8_run1"]
CELLS = {"끔": (), "1 진열대 가까이": CLEAN_AVOID_MORE[:1], "3 경계 이어 쥐기": CLEAN_AVOID_MORE[2:3],
         "4 쓸린 몸": CLEAN_AVOID_MORE[3:], "모두 켬": CLEAN_AVOID_MORE}


def record(tag):
    return next(p for p in sorted((ROOT / "results").glob(f"2026-12-1[46]/**/fleet_{tag}.jsonl")))


def replay(tag, on):
    """{(goal 번호, 다리 이름): [보낸 시각, 막힘으로 본 (시각, 칸) 또는 None, 결과]}, 가장자리 다리마다 막힘으로 본 지도 수, 지도 수."""
    w = World({CLEANER_NAME: "P-1", "pode1": "P-3", "pode2": "P-2"},
              replace(load_params(), clean_avoid=True, **dict.fromkeys(on, True)))
    t, m = w.t, w.t._robots[CLEANER_NAME]
    for o in t._robots.values():
        o.placed = False
    names, legs, leg, edge, maps = {}, {}, None, Counter(), 0
    for text in record(tag).open():
        try:
            r = json.loads(text)
        except ValueError:
            continue
        kind, a = r.get("in"), r.get("args")
        if r.get("cleaners"):
            cleaner = r["cleaners"][0]
            spare = iter(("pode1", "pode2"))
            names = {n: CLEANER_NAME if n == cleaner else next(spare) for n in r["robots"]}
        w.now = r.get("t", w.now)
        target = str(r.get("target_id", ""))
        if kind == "on_costmap" and names.get(a[0]) == CLEANER_NAME:
            lmap = LethalMap.from_runs(*a[1:7], r["t"])
            t.on_costmap(CLEANER_NAME, lmap)
            if m.placed:
                maps += 1
                here = m.x, m.y
                for k, pts in enumerate(t._clean_plan.edges):
                    m.x, m.y = pts[0]
                    edge[k] += t._avoid_ahead(m, t._avoid_maps[CLEANER_NAME], pts) is not None
                m.x, m.y = here
        elif r.get("out") == "MoveCmd" and target.startswith("clean_") and names.get(r["robot"]) == CLEANER_NAME:
            leg = None
            if target.startswith(("clean_line_", "clean_yield")) and r.get("path"):
                leg = (r["goal_id"], target)
                legs[leg] = [r["t"], None, "기록 끝", [q[:2] for q in r["path"]]]
        elif r.get("out") == "CancelCmd" and leg and r.get("goal_id") == leg[0]:
            legs[leg][2], leg = "관제가 거둠", None
        elif kind == "on_move_result" and leg and a[1] == leg[0]:
            legs[leg][2], leg = "끝까지 감" if a[2] else f"실패 {a[3]}", None
        elif kind == "on_robot_state" and a[0] in names:
            o = t._robots[names[a[0]]]
            o.x, o.y, o.placed = a[1], a[2], True
            if o is m and leg and legs[leg][1] is None:
                now = t._avoid_map(m)
                hit = now and t._avoid_ahead(m, now, legs[leg][3], t.params.clean_avoid_look_m,
                                             closer=leg[1].startswith("clean_yield"))
                if hit:
                    legs[leg][1] = (r["t"], hit)
    return legs, edge, maps


def main():
    total, edges, maps, new = {c: Counter() for c in CELLS}, {c: Counter() for c in CELLS}, 0, []
    for tag in RUNS:
        got = {c: replay(tag, on) for c, on in CELLS.items()}
        maps += got["끔"][2]
        line = []
        for c, (legs, edge, _) in got.items():
            for (_, name), v in legs.items():
                kind = "줄" if name.startswith("clean_line") else "비키기"
                total[c][kind] += 1
                total[c][kind, "막힘"] += v[1] is not None
            edges[c] += edge
            line.append(f"{c} {sum(v[1] is not None for (_, n), v in legs.items() if n.startswith('clean_line'))}")
            for key, v in legs.items():
                was = got["끔"][0][key][1]
                if c != "끔" and (v[1] is None) != (was is None):
                    new.append((c, tag, key, v, "새로 막힘" if was is None else "막힘이 풀림"))
        print(f"{tag}: 줄 다리 {sum(n.startswith('clean_line') for _, n in got['끔'][0])}개 가운데 막힘 — " + " · ".join(line))
    print()
    for c in CELLS:
        q = total[c]
        print(f"{c}: 줄 다리 {q['줄', '막힘']} / {q['줄']}, 비키기 다리 {q['비키기', '막힘']} / {q['비키기']}, "
              f"가장자리 다리 0 ~ 3이 막힘으로 보이는 지도 {[edges[c][k] for k in range(4)]} / {maps}장")
    print("\n끔과 다른 다리:")
    for c, tag, key, v, what in new:
        at = "-" if v[1] is None else f"{time.strftime('%T', time.localtime(v[1][0]))} 칸 ({v[1][1][0]:.3f}, {v[1][1][1]:.3f})"
        print(f"  [{c}] {tag} {re.sub('clean_', '', key[1])} (goal {key[0]}): {what}, {at}, 실제로는 {v[2]}")


if __name__ == "__main__":
    main()
