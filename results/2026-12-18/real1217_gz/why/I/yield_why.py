#!/usr/bin/env python3
"""비킬 자리를 못 찾아 집으로 간 때마다 후보가 어느 검사에서 떨어졌는지 적는다.
쓰는 법(WSL, w6_env.sh를 source한 뒤): python3 yield_why.py <저장소> <fleet_record.jsonl> [출력.json]
관제 기록을 ROS 없이 다시 넣는다(tools/replay.py). _clean_yield_leg는 같은 순서 · 같은 검사에 까닭 기록만 더한 사본으로 바꿔 끼우고,
_clean_backup_leg · _clean_tuck_leg는 원본을 부르고 결과(후진은 떨어진 까닭을 다시 셈)만 적는다. 저장소 코드는 고치지 않는다.
다시 넣은 출력이 기록과 줄마다 같은지 첫 줄에 적는다(같으면 사본이 원본과 같은 판단을 냈다는 뜻).
CLEAN_HOME "cannot yield ..."마다 그 순간의 후보 표, 비용 지도 피할 칸(away)으로 막힌 정도, 잣대를 바꾼 때
(여유 0 · 띠 폭 0.2 · 시도 400 · 비용 지도 안 봄) 처음 통과하는 후보를 적는다. 잣대를 바꾼 계산은 결과에 영향을 주지 않는다."""
import collections
import json
import math
import sys
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

REPO = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(REPO / "tools"))
import replay as rp  # noqa: E402
from fleet_core.fleet_map import SHARED  # noqa: E402
from fleet_core.fleet_map.geometry import point_segment_distance, segments_cross  # noqa: E402
from fleet_core.traffic.zone import cleaning as cl  # noqa: E402

C = cl.Cleaning
ORIG = {n: getattr(C, n) for n in ("_clean_yield_leg", "_clean_backup_leg", "_clean_tuck_leg",
                                   "_clean_go_home", "_clean_make_way")}
LOG = []  # 호출마다 한 줄
CUR = {}  # 지금 _clean_make_way 호출 안에서 본 것


def yield_scan(self, m, other, margin=None, band_m=None, tries_max=cl.YIELD_TRIES, rows=None, costmap=True):
    """_clean_yield_leg(cleaning.py:1585)와 같은 순서 · 같은 검사. 후보마다 (점, 까닭, 값)을 rows에 붙인다."""
    plan, p, site = self._clean_plan, self.params, self.site
    margin = p.clean_yield_margin_m if margin is None else margin
    here, pos = (m.x, m.y), (other.x, other.y)
    band = self._clean_band(other, full=True) or [pos]
    way = self._clean_way(other, full=True)
    first = way[1] if way is not None and way[0] == band else 1
    reach = self._band_reach() if band_m is None else band_m / 2 + p.footprint_radius_m
    ahead = self._band_ahead(band) if first == 1 else self._band_ahead(band, first)
    steps = plan.steps(here)
    js, iz = plan.free.nonzero()
    ranked = sorted((float(steps[j, i]), math.dist(here, q), q) for j, i in zip(js, iz)
                    if math.isfinite(steps[j, i])
                    for q in [(float(plan.grid.xs[i]), float(plan.grid.ys[j]))])
    rest = [o for o in self._robots.values() if o is not m and o is not other and o.placed]
    body, start_gap = 2 * p.footprint_radius_m, math.dist(here, pos)
    lmap, away = (self._avoid_map(m) if costmap else None), None
    tries, pre = 0, collections.Counter()
    out = rows if rows is not None else []

    def note(spot, st, why, val=""):
        out.append({"spot": [round(spot[0], 3), round(spot[1], 3)], "grid_m": round(st * plan.grid.res, 3),
                    "try": tries, "why": why, "val": val})

    for st, _, spot in ranked:
        g = cl._path_gap(spot, band)
        if g <= reach + margin:
            pre["band"] += 1
            continue
        if any(math.dist(spot, (o.x, o.y)) <= p.clean_conflict_reach_m for o in rest):
            pre["near_rest"] += 1
            note(spot, st, "near_rest", f"band_gap={g:.3f}")
            continue
        if self._beside_unheld_node(spot, reach):
            pre["beside_unheld_node"] += 1
            note(spot, st, "beside_unheld_node", f"band_gap={g:.3f}")
            continue
        if self._beside_private(spot):
            pre["beside_private"] += 1
            note(spot, st, "beside_private")
            continue
        if lmap is not None and self._avoid_lethal(m, lmap, spot, p.footprint_radius_m):
            pre["avoid_lethal"] += 1
            note(spot, st, "avoid_lethal(costmap object at spot)", f"band_gap={g:.3f}")
            continue
        tries += 1
        if tries > tries_max:
            note(spot, st, "TRIES_EXCEEDED")
            return None, pre, tries - 1
        stage = "plain way"
        try:
            sent, checked = plan.way(here, spot)
            hit = lmap is not None and self._avoid_ahead(m, lmap, sent, closer=True)
            if hit:
                away = self._avoid_away(m, lmap) if away is None else away
                stage = f"way around costmap cells (first way hit {tuple(round(v, 3) for v in hit[:2])})"
                sent, checked = plan.way(here, spot, away)
                if self._avoid_ahead(m, lmap, sent, closer=True):
                    note(spot, st, "avoid_ahead(costmap object on way, also after away)", f"band_gap={g:.3f}")
                    continue
        except ValueError as e:
            note(spot, st, "no_way(ValueError)", f"{stage}: {str(e)[:50]}")
            continue
        L = sum(math.dist(a, b) for a, b in pairwise(sent))
        if len(sent) < 2 or not plan.clear(checked):
            note(spot, st, "too_short_or_not_clear", f"n={len(sent)} len={L:.2f}")
            continue
        if len(ahead) >= 2 and any(segments_cross(a, b, c, d) for a, b in pairwise(sent)
                                   for c, d in pairwise(ahead)):
            note(spot, st, "crosses_ahead_band", f"len={L:.2f} band_gap={g:.3f}")
            continue
        dmin = min(point_segment_distance(pos, a, b) for a, b in pairwise(sent))
        if dmin < min(body, start_gap) - 1e-6:
            note(spot, st, "passes_near_other", f"min_gap={dmin:.3f} < {min(body, start_gap):.3f} len={L:.2f}")
            continue
        if any(cl._path_gap((o.x, o.y), sent) <= p.clean_conflict_reach_m for o in rest):
            who = [o.name for o in rest if cl._path_gap((o.x, o.y), sent) <= p.clean_conflict_reach_m]
            note(spot, st, "way_near_rest", f"{who} len={L:.2f}")
            continue
        leg = self._leg(cl.YIELD, "clean_yield", sent, None)
        bad = [n for n in leg.nodes if site.nodes[n].zone is None
               or site.zones[site.nodes[n].zone].kind != SHARED]
        if bad:
            note(spot, st, "off_shared_floor", f"nodes={bad}")
            continue
        held = [(n, self.grants.node_holder(n)) for n in leg.nodes]
        hb = [(n, h) for n, h in held if h not in ("", m.name)
              and (h != other.name or self._near_its_node(h, n))
              and cl._path_gap(site.node_pose(n), sent) < math.dist(site.node_pose(n), here) - 1e-6]
        if hb:
            note(spot, st, "approaches_held_node", f"{hb} len={L:.2f}")
            continue
        note(spot, st, "PASS", f"len={L:.2f} band_gap={g:.3f}")
        out[-1]["path"] = [[round(a, 3), round(b, 3)] for a, b in sent]
        return replace(leg, nodes=tuple(n for n, h in held if h in ("", m.name))), pre, tries
    return None, pre, tries


def yield_leg(self, m, other):
    rows = []
    leg, pre, tries = yield_scan(self, m, other, rows=rows)
    plan = self._clean_plan
    CUR.setdefault("yield", []).append({
        "t": self._clock(), "m": [round(m.x, 3), round(m.y, 3), round(m.yaw, 2)],
        "other": other.name, "other_pose": [round(other.x, 3), round(other.y, 3)],
        "other_goal": getattr(other.route, "goal", None),
        "band": [[round(a, 3), round(b, 3)] for a, b in (self._clean_band(other, full=True) or [])],
        "free_cells": int(plan.free.sum()), "pre": dict(pre), "tries": tries,
        "found": None if leg is None else list(leg.points[-1]), "rows": rows})
    return leg


def backup_leg(self, m, other):
    leg = ORIG["_clean_backup_leg"](self, m, other)
    p, plan = self.params, self._clean_plan
    here, pos = (m.x, m.y), (other.x, other.y)
    band = self._clean_band(other, full=True) or [pos]
    need = self._band_reach() + p.clean_yield_margin_m
    back = (-math.cos(m.yaw), -math.sin(m.yaw))
    why, step = "never left band within clean_backup_max_m", plan.grid.res
    # cleaning.py:1667 순서: 띠(+여유) 밖으로 나가는 첫 걸음에서만 검사하고 거기서 끝난다
    for n in range(1, math.floor(p.clean_backup_max_m / step + 1e-9) + 1):
        end = (here[0] + back[0] * n * step, here[1] + back[1] * n * step)
        if cl._path_gap(end, band) <= need or self._beside_private(end):
            continue
        d = n * step
        if not plan.clear([here, end]):
            why = f"blocked behind ({d:.3f} m back needed)"
        elif point_segment_distance(pos, here, end) < math.dist(here, pos) - 1e-6:
            why = f"backing goes toward {other.name} ({d:.3f} m)"
        elif any(segments_cross(here, end, a, b) for a, b in pairwise(band)):
            why = f"crosses band ({d:.3f} m)"
        else:
            why = f"avoid/rest/off_floor/held ({d:.3f} m)"
        break
    CUR["backup"] = "found" if leg is not None else why
    return leg


def tuck_leg(self, m, other):
    found = ORIG["_clean_tuck_leg"](self, m, other)
    CUR["tuck"] = "found" if found is not None else "none (tuck.plan or its checks)"
    return found


def go_home(self, m, job, why, leaving=""):
    if "no place out of its way" in why or "cannot yield" in why:
        entry = {"t": self._clock(), "why": why, "tuck": CUR.get("tuck", "not tried (tuck_for same or at spot)"),
                 "backup": CUR.get("backup", "not tried"), "yield": CUR.get("yield", [])}
        LOG.append(entry)
        lmap = self._avoid_map(m)
        if lmap is not None:
            import numpy as np
            plan = self._clean_plan
            away = self._avoid_away(m, lmap)
            xs, ys = np.meshgrid(plan.grid.xs, plan.grid.ys)
            free = plan.free.copy()
            for q, gap in away:
                free &= np.hypot(xs - q[0], ys - q[1]) > gap
            start = plan.grid.cell((m.x, m.y))
            if start is None or not plan.free[start[1], start[0]]:
                start = plan.cov._nearest(plan.grid, plan.free, (m.x, m.y))
            free[start[1], start[0]] = True  # astar는 출발 칸을 빈칸인지 보지 않는다
            reach = plan.cov.reached(free, start)
            near = sorted((round(math.dist(q, (m.x, m.y)), 3), (round(q[0], 3), round(q[1], 3)), round(g, 3))
                          for q, g in away)
            entry["away"] = {"cells": len(away), "gap": round(away[0][1], 3) if away else None,
                             "nearest": near[:6], "start_cell": list(start),
                             "reachable_free_cells_with_away": int(reach.sum()),
                             "free_cells": int(plan.free.sum()),
                             "objects": len(lmap.objects)}
        if entry["yield"]:
            last = entry["yield"][-1]
            m_ = self._robots[m.name]
            other = self._robots[last["other"]]
            # 잣대를 바꾸면 통과하는 후보: 여유 0, 띠 폭 0.2, 시도 상한 없음(400)
            entry["what_if"] = {}
            for tag, kw in (("margin0", {"margin": 0.0}), ("band0.2", {"band_m": 0.2}),
                            ("tries400", {"tries_max": 400}),
                            ("margin0+tries400", {"margin": 0.0, "tries_max": 400}),
                            ("no_costmap", {"costmap": False}),
                            ("no_costmap+tries400", {"costmap": False, "tries_max": 400})):
                rows = []
                leg, pre, tries = yield_scan(self, m_, other, rows=rows, **kw)
                ok = [r for r in rows if r["why"] == "PASS"]
                if ok and lmap is not None and lmap.objects:
                    cells = list(lmap.objects)  # 칸 중심 좌표
                    pts = [tuple(q) for q in ok[0]["path"]]
                    ok[0]["path_gap_to_costmap_objects"] = round(min(cl._path_gap(c, pts) for c in cells), 3)
                entry["what_if"][tag] = {"tries": tries, "pass": ok[0] if ok else None,
                                         "reasons": dict(collections.Counter(r["why"] for r in rows))}
    return ORIG["_clean_go_home"](self, m, job, why, leaving)


def make_way(self, m, other, why):
    CUR.clear()
    return ORIG["_clean_make_way"](self, m, other, why)


C._clean_yield_leg, C._clean_backup_leg, C._clean_tuck_leg = yield_leg, backup_leg, tuck_leg
C._clean_go_home, C._clean_make_way = go_home, make_way


def main():
    path = Path(sys.argv[2])
    lines, (head, *rest), _ = rp._read(path)
    now, produced = [0.0], []
    core = rp.start_core(head, lambda: now[0])
    core.record_to(produced.append)
    for entry in rest:
        if "in" in entry:
            now[0] = entry["t"]
            getattr(core, entry["in"])(*rp._arguments(entry))
    diff = next((i for i, (a, b) in enumerate(zip(lines[1:], produced[1:]), 2) if a != b), None)
    print(f"== {path}: 다시 넣기 출력 {len(produced)}줄 / 기록 {len(lines)}줄, "
          + ("기록과 같음" if diff is None and len(lines) == len(produced) else f"{diff}째 줄부터 다름"))
    for e in LOG:
        print(f"\n-- t={e['t']:.2f} {e['why']}\n   붙어 서기: {e['tuck']} | 후진: {e['backup']}")
        if "away" in e:
            print(f"   비용 지도 피할 칸(away): {e['away']}")
        for y in e["yield"]:
            c = collections.Counter(r["why"] for r in y["rows"])
            print(f"   비킬 점 찾기 t={y['t']:.2f}: pode3 {y['m']} / {y['other']} {y['other_pose']} → {y['other_goal']}")
            print(f"     띠 {y['band']}")
            print(f"     빈칸 {y['free_cells']}개, 띠 안(+여유)으로 뺀 칸 {y['pre'].get('band', 0)}개, "
                  f"A*까지 간 후보 {y['tries']}개, 찾음 {y['found']}")
            print(f"     까닭별: {dict(c)}")
            for r in y["rows"][:60]:
                print(f"       #{r['try']:>2} {r['spot']} 격자 {r['grid_m']:.2f} m  {r['why']}  {r['val']}")
        for tag, w in e.get("what_if", {}).items():
            print(f"   만약 {tag}: 시도 {w['tries']}, 통과 {w['pass']}, 까닭 {w['reasons']}")
    if len(sys.argv) > 3:
        Path(sys.argv[3]).write_text(json.dumps(LOG, ensure_ascii=False, indent=1), encoding="utf-8")


main()
