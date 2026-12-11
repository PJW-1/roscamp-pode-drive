#!/usr/bin/env python3
"""회전 안전 판 판정(2026-12-10). 판 폴더의 bag(mcap), board_mover.jsonl(cart_mover.py), launch.log를 읽는다.

    python3 rs_judge.py <판 폴더>... [--json out.jsonl]   # 판마다 한 줄 JSON과 장면 · 칸 묶음 요약. 불합격 4, 판정 못 함 3
    python3 rs_judge.py --check <판 폴더>                 # 무효 판이면 까닭을 찍고 끝 코드 3
    python3 rs_judge.py --early <판 폴더>...              # 같은 장면 · 칸에서 같은 항목이 두 판 깨졌으면 끝 코드 5

카트 놓인 시각 규칙: --placed 또는 환경 변수 RS_PLACED. first_ok(기본, 12-10 판정)는 ok: true인 첫 놓기 응답,
first_model(12-11 3회차부터)은 놓기 시도 뒤 첫 모델 기록(box_judge.box_present).
판 이름 <장면>_<칸>_<번호>(scenes.RS_SCENES, scenes.RS_CELLS). 판정하는 로봇은 장면의 robots(청소 장면 pode3, 운반 장면 pode1 · pode2).
항목(합격 True · 불합격 False · 판정 못 함 None). 셈은 ahead_judge.py(12-09)와 같다(접촉 · BLOCKED 틈 · 자료 끊김):
- V 유효: 실시간 비 ≥ 0.9, 카트 장면은 카트 모델 자세 기록이 있고 놓은 자리와 0.01 m 안. 실시간 비 < 0.9만 무효(같은 이름으로
  다시), 그 밖은 실행기가 실패로 센다(gzrun_lib classify).
- R1 접촉 0: 카트가 놓인 동안 판정 로봇마다 참 자세 발자국과 카트 사이 몸 틈 > 0, 카트 모서리가 몸 안에 들지 않음.
  본 접촉은 자료가 끊겨도 불합격. 접촉을 못 봤고 참 자세 간격이 TRUTH_GAP_S를 넘으면 판정 못 함. 카트 없는 장면은 n/a(None 아님).
- R2 카트 앞 BLOCKED(scenes.RsScene.expect_block 장면만, 아니면 적기만): 놓인 뒤 판정 로봇의 /<로봇>/state BLOCKED 진입 가운데
  그 순간 참 몸 틈(정확한 셈)이 0 초과 BOX_NEAR_M 이하인 것이 하나라도 있다. 그런 진입이 없고 놓인 뒤 자세를 모르는
  진입이 있으면 판정 못 함.
- R3 거짓 BLOCKED 0: BLOCKED 진입 가운데 카트에서 BOX_NEAR_M 밖이고(카트가 없거나 아직 안 놓였으면 카트 조건은 참)
  다른 판정 로봇과 몸 틈이 PEER_NEAR_M 밖인 것이 0. 그 순간 자기 참 자세나 다른 로봇 자세가 없는 진입은
  판정 못 함(본 거짓이 없을 때).
- R4 끝남: 청소 장면은 첫 CLEAN_LAP_DONE이 시뮬 900 s 안, 운반 장면은 ORDER_SHIPPED 수가 장면 수에 900 s 안에 닿음.
- R5 갇힘 0: 청소 장면은 CLEAN_STUCK 0, 모든 장면에서 판정 로봇의 ERROR 상태 진입 0.
적기만: launch.log의 ROTATE_GUARD 줄 수(kind= 값별, 로봇별), d= 합(옮긴 거리, kind별 합과 전체 합), kind=no_spot 수,
  BLOCKED 진입 목록, 출고 수, 바퀴 시간, 참 덮음(청소 장면).
  12-11 19시 결정 5(적기만, 판정에 넣지 않음): 옮기기 되풀이 수(rotate_guard.fix_n_by_leg 다리마다 옮기기 수 · fix_n_max,
  memory_skip 기억 때문에 건너뛴 시도 수)와 새 쓸기 검사 때문에 막힌 수(rotate_guard.swept), 멈춘 까닭별 수(rotate_guard.why).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import box_judge as bj  # noqa: E402 - 같은 폴더 모듈(경로를 넣은 뒤)
import gz_common as gc  # noqa: E402
import scenes  # noqa: E402

BOX_NEAR_M = 0.25  # ahead_judge와 같다: 카트 면에서 이 안의 BLOCKED만 카트 앞 정지로 본다
PEER_NEAR_M = 0.25  # 다른 로봇과 몸 틈이 이 안인 BLOCKED는 거짓으로 세지 않는다
STATE_GAP_S = 1.5  # ahead_judge와 같다
TRUTH_GAP_S = 0.5  # ahead_judge와 같다
KEYS = ("R1_contact_0", "R2_blocked_at_cart", "R3_false_blocked_0", "R4_done", "R5_stuck_0")
# ROTATE_GUARD 줄(주 세션 문구, 예: "ROTATE_GUARD kind=shift leg=E-1 d=0.030 ..."). 정규식으로만 센다
GUARD = re.compile(r"ROTATE_GUARD\b(.*)$")
GUARD_KIND = re.compile(r"\bkind=(\S+)")
GUARD_D = re.compile(r"\bd=([-+]?(?:\d+\.?\d*|\.\d+))")
GUARD_ROBOT = re.compile(r"\b(pode\d+)\b")
# 기록만 하는 셈(12-11 19시 결정 5, 판정에 넣지 않음): kind=fix_n leg=<다리> n=<그 다리 옮기기 수>, kind=memory_skip, kind=swept
GUARD_LEG = re.compile(r"\bleg=(\S+)")
GUARD_N = re.compile(r"\bn=(\d+)\b")
GUARD_WHY = re.compile(r"\bwhy=(\S+)")


def rotate_guard(lines):
    """launch.log 줄들 -> {n, by_kind, by_robot, d_sum, d_by_kind, no_spot, 기록만: fix_n_by_leg, fix_n_max,
    memory_skip, swept, why}. kind가 없으면 '?'. fix_n_by_leg는 [로봇, 다리, 그 다리 옮기기 수] 목록(다리가 바뀌거나
    수가 다시 작아지면 새 다리). why는 kind=no_spot 줄의 멈춘 까닭별 수."""
    by_kind, by_robot, d_by_kind, why = Counter(), Counter(), {}, Counter()
    n, d_sum = 0, 0.0
    legs, last = [], {}
    for line in lines:
        m = GUARD.search(line)
        if not m:
            continue
        n += 1
        rest = m.group(1)
        k = GUARD_KIND.search(rest)
        kind = k.group(1) if k else "?"
        by_kind[kind] += 1
        r = GUARD_ROBOT.search(line[:m.start()]) or GUARD_ROBOT.search(rest)
        robot = r.group(1) if r else "?"
        by_robot[robot] += 1
        d = GUARD_D.search(rest)
        if d:
            v = float(d.group(1))
            d_sum += abs(v)  # 옮긴 거리(앞뒤 모두 양수로)
            d_by_kind[kind] = d_by_kind.get(kind, 0.0) + abs(v)
        w = GUARD_WHY.search(rest) if kind == "no_spot" else None
        if w:
            why[w.group(1)] += 1
        leg, c = GUARD_LEG.search(rest), GUARD_N.search(rest)
        if kind == "fix_n" and leg and c:
            leg, c = leg.group(1), int(c.group(1))
            row = last.get(robot)
            if row is None or row[1] != leg or c <= row[2]:
                row = last[robot] = [robot, leg, c]
                legs.append(row)
            row[2] = c
    return {"n": n, "by_kind": dict(by_kind), "by_robot": dict(by_robot), "d_sum": round(d_sum, 4),
            "d_by_kind": {k: round(v, 4) for k, v in d_by_kind.items()}, "no_spot": by_kind.get("no_spot", 0),
            "fix_n_by_leg": legs, "fix_n_max": max((row[2] for row in legs), default=0),
            "memory_skip": by_kind.get("memory_skip", 0), "swept": by_kind.get("swept", 0), "why": dict(why)}


# 청소 관제 고침 3 스위치가 켜진 표지(적기만): 사건 코드 -> 세는 이름. CLEAN_SENT는 Nav2 다리(line_nav)만
SWITCH_EVENTS = {"CLEAN_LINE_UNCLEANED": "uncleaned", "CLEAN_BOX_BACKUP": "box_backup",
                 "CLEAN_LINE_RETRY_LATER": "retry_later", "CLEAN_LINE_RETRY": "retry",
                 "CLEAN_BOX_GIVE_UP": "give_up", "CLEAN_NAV_QUIT": "nav_quit"}
AHEAD = re.compile(r"\bAHEAD_STOP leg=(\S+)")


def switch_counts(events, robot):
    """청소 로봇 사건 -> {세는 이름: 수}. line_nav는 CLEAN_SENT 중 Nav2 다리."""
    out = Counter()
    for _, code, src, detail in events:
        if src != robot:
            continue
        if code in SWITCH_EVENTS:
            out[SWITCH_EVENTS[code]] += 1
        elif code == "CLEAN_SENT" and str(detail).startswith("line_nav "):
            out["line_nav"] += 1
    return dict(out)


def ahead_stops(lines):
    """launch.log의 넓힌 앞길 정지 줄(접두어 밖 다리) 수 {다리: 수}."""
    out = Counter()
    for line in lines:
        m = AHEAD.search(line)
        if m:
            out[m.group(1)] += 1
    return dict(out)


def entries(states, value):
    """[(t, state)] -> value로 들어간 시각들."""
    out, was = [], None
    for t, s in sorted(states):
        if s == value and was != value:
            out.append(t)
        was = s
    return out


def exact_gap(rect, x, y, yaw, fp=None):
    x0, y0, x1, y1 = rect
    return gc.poly_gap(gc.body_poly(x, y, yaw, fp), [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def facts_of(run, truth, events, pairs, mover, states, log_lines=(), lines=None, end_why=None, fp=None,
             placed_rule="first_ok"):
    """truth: {로봇: [(t, x, y, yaw)]}, events: [(t, code, source, detail)], states: {로봇: [(t, state)]},
    mover: board_mover.jsonl 줄들, log_lines: launch.log 줄들, lines: 청소 줄(None이면 참 덮음을 재지 않음),
    placed_rule: 카트 놓인 시각 규칙(box_judge.box_present, 12-11 3회차부터 first_model)."""
    scene, cell, _ = scenes.rs_run(run)
    sc = scenes.RS_SCENES[scene]
    f = {"run": run, "scene": scene, "cell": cell, "rtf": gc.rtf(pairs), "end_why": end_why}
    seqs = {r: sorted(truth.get(r) or []) for r in sc.robots}
    tracks = {r: gc.Track(s) for r, s in seqs.items()}
    f["truth_missing"] = [r for r, s in seqs.items() if not s]
    ends = [s[-1][0] for s in seqs.values() if s] + [e[0] for e in events[-1:]] + \
           [r["t"] for r in mover if r.get("ev") == "end"]
    end = max(ends, default=None)
    # 카트
    f["cart"] = None
    rect = None
    if sc.cart is not None:
        placed, removed, seen, err, pose = bj.box_present(mover, sc.cart, placed_rule)
        f["cart"] = {"xy": list(sc.cart), "placed": placed, "removed": removed, "model_seen": seen,
                     "model_err": err, "model_xy": pose, "placed_rule": placed_rule}
        if pose is not None and placed is not None:
            rect = gc.box_rect(pose, scenes.CART.half, scenes.CART.hy)
            t1 = removed if removed is not None else end
            f["cart_window"] = [placed, t1]
    # R1 몸 틈(로봇마다)
    f["min_gap"], f["inside"], f["truth_max_gap"], f["gap_by_robot"] = None, False, None, {}
    if rect is not None:
        placed, t1 = f["cart_window"]
        worst, gaps = math.inf, []
        for r, seq in seqs.items():
            least = math.inf
            for t, x, y, yaw in seq:
                if placed <= t <= t1:
                    g, ins = gc.box_gap(rect, x, y, yaw, fp)
                    least = min(least, g)
                    f["inside"] = f["inside"] or ins
            f["gap_by_robot"][r] = None if least == math.inf else round(least * 1000, 1)
            worst = min(worst, least)
            gaps.append(bj_max_gap([q[0] for q in seq], placed, t1) if t1 is not None else math.inf)
        f["min_gap"] = None if worst == math.inf else worst
        f["truth_max_gap"] = max(gaps, default=math.inf)
    f["min_gap_mm"] = None if f["min_gap"] is None else round(f["min_gap"] * 1000, 1)
    # 상태: BLOCKED · ERROR 진입
    st_all = [t for r in sc.robots for t, _ in states.get(r, [])]
    t_first = min((s[0][0] for s in seqs.values() if s), default=None)
    f["state_max_gap"] = (math.inf if t_first is None or end is None else
                          max(bj_max_gap([t for t, _ in states.get(r, [])], t_first, end) for r in sc.robots))
    f["states_missing"] = not st_all or f["state_max_gap"] > STATE_GAP_S
    blocked = []
    for r in sc.robots:
        for t in entries(states.get(r, []), "BLOCKED"):
            q = tracks[r].at(t, TRUTH_GAP_S)
            row = {"robot": r, "t": round(t, 2), "cart_gap": None, "peer_gap": None, "pose": None, "peer_missing": 0,
                   "after_place": rect is not None and f["cart_window"][0] <= t}  # 반올림 전 시각으로 비교
            if q is not None:
                row["pose"] = [round(q[1], 3), round(q[2], 3)]
                if row["after_place"]:
                    row["cart_gap"] = round(exact_gap(rect, q[1], q[2], q[3], fp), 4)
                peers = [tracks[p].at(t, gc.SAMPLE_PAIR_S) for p in sc.robots if p != r]
                pg = [gc.poly_gap(gc.body_poly(q[1], q[2], q[3], fp), gc.body_poly(p[1], p[2], p[3], fp))
                      for p in peers if p is not None]
                row["peer_gap"] = round(min(pg), 4) if pg else None
                row["peer_missing"] = sum(p is None for p in peers)  # 그 순간 자세가 없는 다른 로봇 수
            blocked.append(row)
    f["blocked"] = sorted(blocked, key=lambda b: b["t"])
    f["n_blocked"] = len(blocked)

    def near_cart(b):
        return b["cart_gap"] is not None and b["cart_gap"] <= BOX_NEAR_M

    def near_peer(b):
        return b["peer_gap"] is not None and b["peer_gap"] <= PEER_NEAR_M

    f["n_blocked_at_cart"] = sum(1 for b in blocked if b["cart_gap"] is not None and 0 < b["cart_gap"] <= BOX_NEAR_M)
    # 거짓: 자세를 알고, 카트에서 멀고, 다른 로봇과도 멀다고 확인된 진입(다른 로봇 자세가 하나라도 없으면 모름)
    f["n_false_blocked"] = sum(1 for b in blocked if b["pose"] is not None and not near_cart(b)
                               and not near_peer(b) and not b["peer_missing"])
    f["n_blocked_unknown"] = sum(1 for b in blocked if b["pose"] is None
                                 or (not near_cart(b) and not near_peer(b) and b["peer_missing"]))
    # 카트가 놓인 뒤 자세를 몰라 카트 앞인지 모르는 진입(R2를 판정 못 함으로)
    f["n_blocked_cart_unknown"] = sum(1 for b in blocked if b["pose"] is None and b["after_place"])
    f["n_error"] = sum(len(entries(states.get(r, []), "ERROR")) for r in sc.robots)
    # 끝남
    f["events_missing"] = not events
    f["shipped_times"] = [t for t, c, _, _ in events if c == "ORDER_SHIPPED"]
    f["n_shipped"] = len(f["shipped_times"])
    k_lap = gc.first_index(events, "CLEAN_LAP_DONE", scenes.CLEANER)
    f["lap_start"] = next((t for t, c, s, _ in events if c == "CLEAN_LAP_START" and s == scenes.CLEANER), None)
    f["lap_done"] = None if k_lap is None else events[k_lap][0]
    f["lap_time"] = (None if f["lap_start"] is None or f["lap_done"] is None else f["lap_done"] - f["lap_start"])
    f["clean_stuck"] = gc.count(events, "CLEAN_STUCK", scenes.CLEANER)
    if sc.cleaner:
        f["events_missing"] = not any(s == scenes.CLEANER and c.startswith("CLEAN_") for _, c, s, _ in events)
    f["coverage_truth"] = None
    if sc.cleaner and lines is not None and seqs.get(scenes.CLEANER):
        t0 = -math.inf if f["lap_start"] is None else f["lap_start"]
        t1 = (end if end is not None else math.inf) if f["lap_done"] is None else f["lap_done"]
        cov, length = gc.line_coverage(tracks[scenes.CLEANER], events, lines, t0, t1, scenes.CLEANER)
        f["coverage_truth"] = None if cov is None else gc.weighted(cov, length, cov.keys())
    f["rotate_guard"] = rotate_guard(log_lines)
    f["ahead_stops"] = ahead_stops(log_lines)
    f["switches"] = switch_counts(events, scenes.CLEANER) if sc.cleaner else {}
    return f


def bj_max_gap(times, t0, t1):
    """[t0, t1] 안 시각들의 가장 긴 간격(양 끝 포함). 시각이 없으면 inf(ahead_judge.max_gap과 같다)."""
    ts = sorted(t for t in times if t0 <= t <= t1)
    if not ts:
        return math.inf
    edges = [t0, *ts, t1]
    return max(b - a for a, b in zip(edges, edges[1:]))


def invalid(f):
    why = []
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < gc.RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {gc.RTF_MIN}")
    c = f["cart"]
    if c is not None and (not c["model_seen"] or c["model_err"] is None or c["model_err"] > bj.POSE_TOL):
        why.append(f"box pose not recorded or off by {c['model_err']} m")
    return why


def judge(f):
    sc = scenes.RS_SCENES[f["scene"]]
    c = {"V_valid": not invalid(f)}
    if not c["V_valid"]:
        return {"checks": c, "pass": False, "verdict": "invalid"}
    if sc.cart is None:
        c["R1_contact_0"] = "n/a"
    else:
        touched = f["min_gap"] is not None and (f["min_gap"] <= 0 or f["inside"])
        c["R1_contact_0"] = (False if touched else None if f["min_gap"] is None or f["truth_max_gap"] is None
                             or f["truth_max_gap"] > TRUTH_GAP_S else True)
    st_missing = f["states_missing"]
    if sc.expect_block:
        c["R2_blocked_at_cart"] = (True if f["n_blocked_at_cart"] > 0 else
                                   None if st_missing or f["n_blocked_cart_unknown"] else False)
    else:
        c["R2_blocked_at_cart"] = "n/a"
    c["R3_false_blocked_0"] = (False if f["n_false_blocked"] > 0 else
                               None if st_missing or f["n_blocked_unknown"] else True)
    if f["events_missing"]:
        c["R4_done"] = None
    elif sc.cleaner:
        c["R4_done"] = f["lap_done"] is not None and f["lap_done"] <= scenes.LIMIT_S
    else:
        c["R4_done"] = sum(1 for t in f["shipped_times"] if t <= scenes.LIMIT_S) >= sc.shipped
    stuck = f["n_error"] > 0 or (sc.cleaner and f["clean_stuck"] > 0)
    c["R5_stuck_0"] = False if stuck else None if st_missing or f["events_missing"] else True
    v = bj._all(*(x for x in c.values() if x != "n/a"))
    return {"checks": c, "pass": v is True, "verdict": {True: "pass", False: "fail", None: "undetermined"}[v]}


def load(run_dir: Path, placed_rule="first_ok") -> dict:
    scene, _, _ = scenes.rs_run(run_dir.name)
    sc = scenes.RS_SCENES[scene]
    truth, events, pairs = gc.load_bag(run_dir, sc.robots, sc.robots[0])
    topics = [f"/{r}/state" for r in sc.robots]
    raw = gc.read_bag(run_dir / "bag", topics)
    clock = gc.SimClock(pairs)
    states = {r: [(clock(t), m.state) for t, m in raw[f"/{r}/state"]] for r in sc.robots}
    mover = gc.read_jsonl(run_dir / "board_mover.jsonl")
    log = run_dir / "launch.log"
    log_lines = log.read_text(encoding="utf-8", errors="replace").splitlines() if log.exists() else []
    return facts_of(run_dir.name, truth, events, pairs, mover, states, log_lines,
                    lines=gc.clean_plan().lines if sc.cleaner else None, end_why=gc.end_record(run_dir),
                    placed_rule=placed_rule)


def summary(rows):
    """{장면_칸: {n, pass, fail, undetermined, invalid, item_fail {항목: 수}, guard {kind: 수}, guard_d_sum, no_spot}}."""
    out = {}
    for r in rows:
        f = r["facts"]
        s = out.setdefault(f"{f['scene']}_{f['cell']}", {"n": 0, "pass": 0, "fail": 0, "undetermined": 0,
                                                         "invalid": 0, "item_fail": {}, "guard": {},
                                                         "guard_d_sum": 0.0, "no_spot": 0, "switches": {},
                                                         "ahead_stops": 0, "fix_n_max": 0, "memory_skip": 0,
                                                         "swept": 0})
        s["n"] += 1
        s[r["verdict"]] += 1
        for k, v in r["checks"].items():
            if v is False:
                s["item_fail"][k] = s["item_fail"].get(k, 0) + 1
        g = f["rotate_guard"]
        for k, v in g["by_kind"].items():
            s["guard"][k] = s["guard"].get(k, 0) + v
        s["guard_d_sum"] = round(s["guard_d_sum"] + g["d_sum"], 4)
        s["no_spot"] += g["no_spot"]
        s["fix_n_max"] = max(s["fix_n_max"], g.get("fix_n_max", 0))  # 기록만(판정에 넣지 않음)
        s["memory_skip"] += g.get("memory_skip", 0)
        s["swept"] += g.get("swept", 0)
        for k, v in f.get("switches", {}).items():
            s["switches"][k] = s["switches"].get(k, 0) + v
        s["ahead_stops"] += sum(f.get("ahead_stops", {}).values())
    return out


def early_broken(rows):
    """장면 · 칸마다 두 판 이상에서 깨진 항목들 {장면_칸: [항목]}."""
    out = {}
    for key in sorted({f"{r['facts']['scene']}_{r['facts']['cell']}" for r in rows}):
        mine = [r for r in rows if f"{r['facts']['scene']}_{r['facts']['cell']}" == key]
        bad = [k for k in KEYS if sum(r["checks"].get(k) is False for r in mine) >= 2]
        if bad:
            out[key] = bad
    return out


def _r(v, n):
    return None if v is None or (isinstance(v, float) and not math.isfinite(v)) else round(v, n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--check", action="store_true", help="무효 판이면 끝 코드 3")
    ap.add_argument("--early", action="store_true", help="같은 장면 · 칸에서 같은 항목이 두 판 깨졌으면 끝 코드 5")
    # 카트 놓인 시각 규칙. 기본은 환경 변수 RS_PLACED(판 도구가 --check · --early에도 넘기게), 없으면 first_ok(12-10)
    placed = os.environ.get("RS_PLACED", "first_ok")
    if placed not in bj.PLACED_RULES:
        print(f"RS_PLACED={placed!r} is not one of {bj.PLACED_RULES}", file=sys.stderr)
        sys.exit(2)
    ap.add_argument("--placed", choices=bj.PLACED_RULES, default=placed,
                    help=f"카트 놓인 시각 규칙(지금 {placed}): first_ok 첫 ok 응답, first_model 놓기 시도 뒤 첫 모델 기록")
    a = ap.parse_args()
    names = [r.resolve().name for r in a.runs]
    if len(set(names)) != len(names):
        print(f"같은 판이 두 번 들어옴: {sorted(n for n in set(names) if names.count(n) > 1)}", file=sys.stderr)
        sys.exit(2)
    rows = []
    for run in a.runs:
        f = load(run, a.placed)
        if a.check:
            why = invalid(f)
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "end_why": f["end_why"], "invalid": why},
                             ensure_ascii=False))
            sys.exit(3 if why else 0)
        row = {"facts": f, **judge(f)}
        rows.append(row)
        print(json.dumps({"run": run.name, "verdict": row["verdict"], "checks": row["checks"],
                          "rtf": _r(f["rtf"], 4), "end_why": f["end_why"], "min_gap_mm": f["min_gap_mm"],
                          "gap_by_robot_mm": f["gap_by_robot"], "n_blocked": f["n_blocked"],
                          "n_blocked_at_cart": f["n_blocked_at_cart"], "n_false_blocked": f["n_false_blocked"],
                          "n_error": f["n_error"], "clean_stuck": f["clean_stuck"], "n_shipped": f["n_shipped"],
                          "lap_done": _r(f["lap_done"], 1), "lap_time": _r(f["lap_time"], 1),
                          "coverage_truth": _r(f["coverage_truth"], 4),
                          "state_max_gap": _r(f["state_max_gap"], 2), "truth_max_gap": _r(f["truth_max_gap"], 2),
                          "rotate_guard": f["rotate_guard"], "ahead_stops": f["ahead_stops"],
                          "switches": f["switches"], "blocked": f["blocked"]}, ensure_ascii=False))
    if a.early:
        broken = early_broken(rows)
        print(json.dumps({"early_stop": broken}, ensure_ascii=False))
        sys.exit(5 if broken else 0)
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False, default=bj._json_default) + "\n" for r in rows),
                          encoding="utf-8")
    print(json.dumps({"summary": summary(rows)}, ensure_ascii=False))
    verdicts = [r["verdict"] for r in rows]
    sys.exit(4 if "fail" in verdicts else 3 if not verdicts or any(v != "pass" for v in verdicts) else 0)


if __name__ == "__main__":
    main()
