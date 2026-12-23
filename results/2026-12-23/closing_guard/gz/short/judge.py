#!/usr/bin/env python3
"""단계 3(README 2.3) 판정: judge.py <묶음 폴더> [--config cg_scenarios.yaml] [--json out.json]
묶음 폴더는 batch.sh의 OUT(legs/*.json과 장면마다 <장면>/launch_*.out). 판마다 잰 값과 장면마다 기준 (a) ~ (e), 기록만 항목,
조기 종료 표시(앞 3판이 같은 까닭으로 실패)를 찍는다. 조기 종료는 표시만 한다(bench_node는 칸을 멈추지 않는다).

판마다 재는 것(README 2.3)
- 사람과 닿음: 참 자세의 몸 다각형(local costmap 발자국)과 사람 원(반지름) 사이가 collision_m(0.005) 이하가 된 횟수
- 전진하며 닿음: 그 가운데 닿기 시작 전 forward_window_s(0.3) 안에 cmd_vel.x > forward_cmd_mps(0.02)가 있던 것
- 진열대 · 벽과 닿음: 몸 다각형과 벽 · 진열대 사각형 사이 collision_m 이하가 된 횟수
- 도착: Nav2 SUCCEEDED이면서 끝 참 위치가 목표 arrive_m(0.10) 안. 도착 시간은 goal을 보낸 때부터 결과까지(sim 초)
- 멈춤 · 비키기: closing_guard/state가 stop · dodge로 들어간 횟수와 머문 시간(0.5 s 넘게 새 글이 없으면 idle로 본다,
  pode_fsm과 같은 규칙). 비키기 종류는 controller_server 로그의 CLOSING_DODGE kind=...(로그가 없으면 셀 수 없음으로 적는다)
- 비키다 닿음: state가 dodge인 동안 사람 · 진열대 · 벽과 닿은 표본이 있음
"""
import argparse
import json
import math
import re
import statistics as st
import sys
from bisect import bisect_right
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

STALE_S = 0.5
ARM_NAMES = ("off", "stop", "dodge")
LOG = re.compile(r"\[(\d+\.\d+)\] \[[\w.]*controller_server\]: (CLOSING_\w+)(.*)")


# ---- 거리 ----
def poly_circle(poly, centre, r):
    """다각형과 원 사이 거리(겹치면 0)."""
    if mv._inside(centre, poly):
        return 0.0
    d = min(mv._seg_dist(centre, a, b) for a, b in zip(poly, poly[1:] + poly[:1], strict=False))
    return max(0.0, d - r)


def onsets(series, limit):
    """[(t, d)]에서 d가 limit 이하로 들어간 시각들."""
    out, below = [], False
    for t, d in series:
        if d <= limit and not below:
            out.append(t)
        below = d <= limit
    return out


def guard_at(guard, t):
    """t에 감싸개 상태(마지막 글이 STALE_S보다 오래되면 idle)."""
    times = [g[0] for g in guard]
    k = bisect_right(times, t) - 1
    if k < 0 or t - guard[k][0] > STALE_S:
        return "idle"
    return guard[k][1]


def guard_episodes(guard, t0, t1, kind):
    """state가 kind로 들어간 횟수와 머문 시간(STALE_S 규칙을 따라 0.05 s 간격으로 본다)."""
    count, total, prev, t = 0, 0.0, "idle", t0
    while t <= t1:
        now = guard_at(guard, t)
        if now == kind:
            total += 0.05
            count += prev != kind
        prev, t = now, t + 0.05
    return count, total


def dodge_kinds(lines, w0, w1):
    kinds, counts = Counter(), Counter()
    for line in lines:
        m = LOG.search(line)
        if not m or not (w0 <= float(m[1]) <= w1):
            continue
        counts[m[2]] += 1
        if m[2] == "CLOSING_DODGE":
            k = re.search(r"kind=(\S+)", m[3])
            kinds[k[1] if k else "?"] += 1
    return kinds, counts


# ---- 한 판 ----
def leg(rec, cfg, body, statics, log_lines):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    cmd = mt.within(rec["cmd"], t0, t1)
    guard = rec.get("guard", [])
    movers = [cfg["movers"][n] for n in rec.get("movers_names", [])]
    track, times = rec["movers"], [m[0] for m in rec["movers"]]
    limit = cfg["collision_m"]
    wall_s, person_s = [], []
    for t, x, y, yaw in truth:
        shape = mv.to_world(body, x, y, yaw)
        wall_s.append((t, min(mv.poly_dist(shape, r) for r in statics)))
        k = bisect_right(times, t) - 1  # t 또는 그 앞의 마지막 사람 자세(뒤 자세를 미리 쓰지 않는다)
        if movers and k >= 0:
            person_s.append((t, min(poly_circle(shape, tuple(pose[:2]), m.size[0])
                                    for m, pose in zip(movers, track[k][1:], strict=False))))
    hits = onsets(person_s, limit)
    fwd = [tc for tc in hits if any(c[1] > cfg["forward_cmd_mps"] for c in cmd
                                    if tc - cfg["forward_window_s"] <= c[0] <= tc)]
    walls = onsets(wall_s, limit)
    dodge_touch = sum(d <= limit and guard_at(guard, t) == "dodge" for t, d in wall_s + person_s)
    goal = cfg["goal"]
    end_err = math.dist(truth[-1][1:3], (goal["x"], goal["y"])) if truth else None
    ok = rec["status"] == "SUCCEEDED" and end_err is not None and end_err <= cfg["arrive_m"]
    stops, stop_s = guard_episodes(guard, t0, t1, "stop")
    dodges, dodge_s = guard_episodes(guard, t0, t1, "dodge")
    kinds, lines = dodge_kinds(log_lines, rec.get("wall_t0") or 0.0, rec.get("wall_t1") or 0.0)
    if not ok:
        end = truth[-1][1:3] if truth else (math.nan, math.nan)
        reason = f"{rec['status']}@({round(end[0], 1)}, {round(end[1], 1)})"
    else:
        reason = "person contact" if hits else "shelf contact" if walls else ""
    return {"scenario": rec["scenario"], "controller": rec["controller"], "repeat": rec["repeat"],
            "status": rec["status"], "ok": ok, "end_err_m": end_err, "time_s": t1 - t0,
            "person_hits": len(hits), "person_fwd_hits": len(fwd), "wall_hits": len(walls),
            "person_min_m": min((d for _, d in person_s), default=None),
            "wall_min_m": min((d for _, d in wall_s), default=None),
            "stops": stops, "stop_s": round(stop_s, 2), "dodges": dodges, "dodge_s": round(dodge_s, 2),
            "dodge_kinds": dict(kinds), "log_counts": dict(lines), "dodge_touch_samples": dodge_touch,
            "guard_msgs": sum(1 for t, _ in guard if t0 <= t <= t1), "retried": rec.get("retried", False),
            "replaced": rec.get("replaced", False), "reason": reason}


# ---- 묶음 ----
def arm_of(cfg, controller):
    return dict(zip(cfg["controllers"], ARM_NAMES, strict=True)).get(controller, controller)


def verdicts(rows, cfg, repeats):
    out, sums = [], Counter()
    scenes = list(cfg["scenarios"])
    for sc in scenes:
        by = {a: sorted((r for r in rows if r["scenario"] == sc and r["arm"] == a and not r.get("unmeasured")),
                        key=lambda r: r["repeat"]) for a in ARM_NAMES}
        skipped = [(r["arm"], r["repeat"], r["unmeasured"]) for r in rows if r["scenario"] == sc and r.get("unmeasured")]
        n = {a: len(by[a]) for a in ARM_NAMES}
        legs = {a: sum(r["person_hits"] > 0 for r in by[a]) for a in ARM_NAMES}
        fwd = {a: sum(r["person_fwd_hits"] > 0 for r in by[a]) for a in ARM_NAMES}
        wall = {a: sum(r["wall_hits"] for r in by[a]) for a in ARM_NAMES}
        miss = {a: sum(not r["ok"] for r in by[a]) for a in ARM_NAMES}
        touch = {a: sum(r["dodge_touch_samples"] > 0 for r in by[a]) for a in ARM_NAMES}
        for a in ARM_NAMES:
            sums[a] += legs[a]
        full = all(n[a] == repeats for a in ARM_NAMES)
        v = {"a": wall["stop"] == 0 and wall["dodge"] == 0,
             "b": fwd["stop"] <= fwd["off"] and fwd["dodge"] <= fwd["off"],
             "c_scene": legs["dodge"] <= legs["stop"],
             "d": miss["dodge"] <= 1,
             "e": sum(touch.values()) == 0}
        early = {}
        for a in ARM_NAMES:
            first = [r["reason"] for r in by[a][:3]]
            if len(first) == 3 and first[0] and len(set(first)) == 1:
                early[a] = first[0]
        times = {a: [r["time_s"] for r in by[a] if r["ok"]] for a in ARM_NAMES}
        med = {a: st.median(times[a]) if times[a] else None for a in ARM_NAMES}
        out.append({"scenario": sc, "legs": n, "full": full, "unmeasured": skipped, "person_contact_legs": legs,
                    "person_fwd_contact_legs": fwd, "wall_contacts": wall, "arrive_fail": miss,
                    "dodge_touch_legs": touch, "verdict": v, "early_stop": early,
                    "median_time_s": med,
                    "time_ratio_vs_off": {a: (med[a] / med["off"] if med[a] and med["off"] else None)
                                          for a in ARM_NAMES},
                    "stops": {a: [r["stops"] for r in by[a]] for a in ARM_NAMES},
                    "dodges": {a: [r["dodges"] for r in by[a]] for a in ARM_NAMES},
                    "stop_s": {a: [r["stop_s"] for r in by[a]] for a in ARM_NAMES},
                    "dodge_s": {a: [r["dodge_s"] for r in by[a]] for a in ARM_NAMES},
                    "dodge_kinds": {a: dict(sum((Counter(r["dodge_kinds"]) for r in by[a]), Counter()))
                                    for a in ARM_NAMES}})
    c_sum = sums["dodge"] < sums["stop"]
    return out, {"person_contact_legs_all_scenes": dict(sums), "c_sum": c_sum}


def yes(b):
    return "통과" if b else "미달"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--config", default=str(HERE / "cg_scenarios.yaml"))
    ap.add_argument("--json")
    args = ap.parse_args(argv)
    cfg = mv.load(args.config)
    body, statics = mt.footprint(), mt.arena_rects()
    out = Path(args.out)
    rows = []
    for f in sorted((out / "legs").glob("*.json")):
        rec = json.loads(f.read_text(encoding="utf-8"))
        lines = []
        for log in sorted((out / rec["scenario"]).glob("launch_*.out")):
            lines += log.read_text(encoding="utf-8", errors="replace").splitlines()
        row = leg(rec, cfg, body, statics, lines)
        row["arm"] = arm_of(cfg, rec["controller"])
        # 잴 수 없는 판: 감싸개 칸인데 그 판의 goal을 보낸 뒤 받은 상태 글이 없음(빈 기록을 idle로 읽지 않게, 다시 시도 앞의
        # 늦은 글은 세지 않음), 모형 자세 요청이 Gazebo에 안 들어감
        row["unmeasured"] = ((["no closing_guard/state"] if row["arm"] in ("stop", "dodge") and not row["guard_msgs"] else [])
                             + ([f"mover pose errors {rec.get('pose_errors')}"] if rec.get("pose_errors") else []))
        rows.append(row)
        print(" ".join(f"{k}={v}" for k, v in row.items()))
    scenes, total = verdicts(rows, cfg, cfg["repeats"])
    print()
    for s in scenes:
        v = s["verdict"]
        print(f"== {s['scenario']} 판 수 {s['legs']}{'' if s['full'] else ' (판 부족: 판정 못 함)'}")
        if s["unmeasured"]:
            print(f"  잴 수 없어 뺀 판: {s['unmeasured']}")
        print(f"  (a) 진열대 · 벽 닿음 멈춤 {s['wall_contacts']['stop']} · 비키기 {s['wall_contacts']['dodge']}"
              f" (끔 {s['wall_contacts']['off']}): {yes(v['a'])}")
        f = s["person_fwd_contact_legs"]
        print(f"  (b) 전진하며 사람에 닿은 판 끔 {f['off']} · 멈춤 {f['stop']} · 비키기 {f['dodge']}: {yes(v['b'])}")
        c = s["person_contact_legs"]
        print(f"  (c) 사람과 닿은 판 끔 {c['off']} · 멈춤 {c['stop']} · 비키기 {c['dodge']}: 장면 {yes(v['c_scene'])}")
        print(f"  (d) 비키기 칸 도착 실패 {s['arrive_fail']['dodge']} (끔 {s['arrive_fail']['off']} ·"
              f" 멈춤 {s['arrive_fail']['stop']}): {yes(v['d'])}")
        print(f"  (e) 비키다 닿은 판 {s['dodge_touch_legs']}: {yes(v['e'])}")
        if s["early_stop"]:
            print(f"  조기 종료 표시(앞 3판 같은 까닭): {s['early_stop']}")
        print(f"  기록: 도착 시간 가운데값 {s['median_time_s']} · 끔 대비 {s['time_ratio_vs_off']}")
        print(f"  기록: 멈춤 횟수 {s['stops']} 시간 {s['stop_s']} · 비키기 횟수 {s['dodges']} 시간 {s['dodge_s']}"
              f" · 종류 {s['dodge_kinds']}")
    t = total["person_contact_legs_all_scenes"]
    print(f"== (c) 세 장면 합 사람과 닿은 판: 비키기 {t.get('dodge', 0)} < 멈춤 {t.get('stop', 0)}: {yes(total['c_sum'])}")
    every = all(s["full"] for s in scenes) and total["c_sum"] and all(
        all(s["verdict"].values()) for s in scenes)
    print(f"== 단계 3 전체: {'합격' if every else '불합격 또는 판정 못 함'}")
    if args.json:
        Path(args.json).write_text(json.dumps({"legs": rows, "scenes": scenes, "total": total,
                                               "pass": every}, ensure_ascii=False, indent=1),
                                   encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
