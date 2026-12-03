"""run_5 관제 기록을 같은 코드로 재생해, 청소 로봇 다리가 거절된 까닭과 운반 로봇 경로를 못 쓴 까닭을 적는다.

    cause_replay.py <fleet_record.jsonl> [--json out.json]
관제 상태는 바꾸지 않는다: _clean_admit을 감싸 결과만 적고, _nav_plan 조건은 읽기만 한다.
재생 출력이 기록과 한 줄이라도 다르면 결과를 쓰지 않는다.
"""
import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("replay", REPO / "tools" / "replay.py")
rp = importlib.util.module_from_spec(spec)
sys.modules["replay"] = rp
spec.loader.exec_module(rp)

from fleet_core.fleet_map import NAV_GOAL  # noqa: E402
from fleet_core.fleet_map.geometry import point_segment_distance  # noqa: E402
from fleet_core.traffic.zone.robots import ORDER  # noqa: E402

WINDOWS = ((195.0, 245.0), (270.0, 300.0))
PROBES = (196.3, 201.5, 208.4, 210.5, 210.768, 215.0, 220.1, 222.9, 282.9)


def plan_why(tr, m):
    """_nav_plan이 None을 내는 첫 조건(order_answers.py 79~93줄과 같은 순서). 쓸 수 있으면 ''."""
    p, plan, route, mo, goal = tr.params, m.plan, m.route, m.move_order, m.goal
    if not p.clean_band_from_plan:
        return "clean_band_from_plan off"
    if plan is None:
        return "no plan received"
    if goal is None:
        return "no goal (standing)"
    if route is None or mo is None:
        return "no route / move order"
    if goal.mode != ORDER:
        return f"goal mode {goal.mode}"
    if tr._mode(m) != NAV_GOAL:
        return f"piece mode {tr._mode(m)!r} (not nav_goal)"
    cut = next((c for c in mo.cuts[:mo.given] if c[1] <= route.done < c[2]), None)
    if cut is None:
        return "no cut for this piece"
    if (plan.order_id, plan.seq) != (mo.id, cut[0]):
        return f"plan is for {plan.order_id} seq {plan.seq}, piece is {mo.id} seq {cut[0]}"
    if tr._clock() - plan.at > p.clean_plan_max_age_s:
        return f"plan {tr._clock() - plan.at:.1f} s old"
    pts = plan.points
    if not pts:
        return "plan has no points"
    if math.dist(pts[-1], route.edges[cut[2] - 1].points[-1]) > p.clean_plan_off_m:
        return "plan end off the piece end"
    i = min(range(len(pts) - 1), key=lambda j: point_segment_distance((m.x, m.y), pts[j], pts[j + 1]))
    if point_segment_distance((m.x, m.y), pts[i], pts[i + 1]) > p.clean_plan_off_m:
        return "robot off the plan"
    return ""


def robot_view(tr, m):
    goal = m.goal
    plan = m.plan
    return {"x": round(m.x, 3), "y": round(m.y, 3),
            "goal": None if goal is None else {"mode": goal.mode, "end": getattr(goal, "end", None)},
            "piece_mode": tr._mode(m),
            "plan": None if plan is None else {"order": plan.order_id, "seq": plan.seq,
                                               "at": plan.at, "points": len(plan.points or ())},
            "plan_why": plan_why(tr, m),
            "wanted": list(tr._wanted(m))}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("record", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    lines, entries, _ = rp._read(a.record)
    head, *rest = entries
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    tr = core.traffic
    cleaner = (head.get("cleaners") or ["pode3"])[0]
    admits = []
    real_admit = tr._clean_admit

    def admit(m, leg, leaving=""):
        out = real_admit(m, leg, leaving)
        if m.name == cleaner and any(lo <= now[0] <= hi for lo, hi in WINDOWS):
            admits.append({"t": now[0], "kind": leg.kind, "target": leg.target,
                           "end": [round(v, 3) for v in leg.points[-1]], "why": out[1] or "",
                           "leaving": leaving})
        return out
    tr._clean_admit = admit
    probes, todo = [], list(PROBES)
    for entry in rest:
        if "in" not in entry:
            continue
        while todo and entry["t"] > todo[0]:
            t = todo.pop(0)
            job = tr._cleaners[cleaner]
            probes.append({"t": t, "cleaner": {"stage": job.stage, "homing": job.homing,
                                               "stuck_since": job.stuck_since, "goal_id": job.goal_id,
                                               "yield_for": job.yield_for},
                           "robots": {n: robot_view(tr, o) for n, o in tr._robots.items()
                                      if n != cleaner and o.placed}})
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
    same = len(produced) >= len(lines) and lines[1:] == produced[1:len(lines)]
    out = {"record": str(a.record), "same_as_recorded": same, "admits": admits if same else [],
           "probes": probes if same else []}
    print("재생", "같음" if same else "다름(결과 안 냄)")
    if same:
        last = None
        for r in admits:
            key = (r["kind"], r["target"], r["why"])
            if key != last:
                print(f"  {r['t']:7.2f} {r['kind']:9s} {r['target']:12s} {r['end']} {r['why'] or 'OK'}")
                last = key
        for pr in probes:
            print(f"-- {pr['t']} cleaner {pr['cleaner']}")
            for n, v in pr["robots"].items():
                print(f"   {n} ({v['x']}, {v['y']}) goal {v['goal']} piece {v['piece_mode']!r} "
                      f"plan {v['plan']} → {v['plan_why'] or 'usable'} wanted {v['wanted']}")
    if a.json:
        a.json.write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
