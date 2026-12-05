"""TT-74 실물 판정: 스택별 분석 결과(tt74_analyze.py가 낸 JSON)를 모아 기준 문서 4 · 5 · 6절대로 판정한다. ROS 없이 돈다.
  python3 tt74_judge.py --r1 analysis/1208_A1.json analysis/1208_B1.json ... [--r2 analysis/1209_A1.json ...]
      [--out verdict.json] [--md verdict.md]
기준: docs/tt74_real_criteria_2026-12-07.md(브랜치 docs/tt74-real-criteria-2026-12-07 21a51756).
- 후보 (가) = 스택 A1 · A2(regen 끔), (나) = B1 · B2(regen 켬). controller는 FollowPathMPPI_G, RPP는 FollowPathGoal.
- 버릴 구간(5절): D1(운영자 메모 + bag 확인), D4(운영자 메모), D5(selection_ok 거짓, 연결이 끊겨 bag에 실패 근거가
  없는 구간), D6(쓰로틀 메모가 붙은 구간부터 그 스택 끝까지). 실패(S1 ~ S4)가 난 구간은 버리지 않는다(끊긴 구간이라도
  bag에 CANCELED · ABORTED나 10 s 멈춤이 있으면 실패로 센다).
  D2가 난 스택(줄자 차이 0.05 m 넘음)은 세지 않지만 그 실패 · 접촉은 안전 판정에 넣는다. 버린 구간은 같은 짝의
  다시 돌기(redo_of) 구간이 같은 방향으로 메운다. 버리지 않은 짝의 다시 돌기 구간은 세지 않는다.
- 안전(4.1): S1 성공, S2 접촉(버린 구간 · 다시 돌기 구간의 접촉도 셈), S3 10 s 멈춤(10 s 포함), S4 사람 개입, C1 계산 시간
  (p95 25 ms 이하, 50 ms 초과 0, 50 ms 초과로 멈춘 스택이 있으면 미달, 값이 없으면 모름 -> 6절 4번), C2 예측 계산 시간
  (요약 줄 predict_us_mean 50 us 이하, predict_over_500us가 calls의 1 % 이하. 요약 줄이 없으면 모름 -> 판정 못 함 6절 4번).
- R2: 주문마다 2.2절 확인, G 주문의 예측 비율 · 정착 표시(6절 3번), RPP 주문 실패(6절 6번), goal 구간이 없는 주문(6절 4번).
- 품질(4.2, R1): W1 ~ W6. 판정 못 함(6절), 결정(4.3), regen 고르기(4.4).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

G = "FollowPathMPPI_G"
RPP = "FollowPathGoal"
CANDS = {"ga": ("A1", "A2"), "na": ("B1", "B2")}
NAME = {"ga": "(가) G_settle_v3", "na": "(나) G_settle_v3_regen"}
P95_MAX, OVER_MS = 25.0, 50.0
PRED_MEAN_US, PRED_OVER_FRAC = 50.0, 0.01
PRED_MIN, UNKNOWN_MAX = 0.90, 0.05
LEGS_X, LEGS_RPP, LEGS_RPP_SKIP = 12, 24, 12
R2_ORDERS_X, R2_ORDERS_RPP = 4, 8
C2_SCOPE = "스택 전체"
DIRS = ("to_e3", "to_oout")
STALL_S = 10.0  # S3: 10 s 동안 멈춘 창이 있으면 실패(10.0 포함)
R2_GOALS_PER_ORDER = 2  # 2.4절: 주문마다 Nav2 goal 구간 둘


def cand_of(stack: str) -> str:
    return "ga" if stack.startswith("A") else "na"


def nearest_rank_p95(vals):
    v = sorted(vals)
    if not v:
        return None
    return v[min(max(int(math.ceil(0.95 * len(v) - 1e-9)), 1), len(v)) - 1]


def mean(vals):
    vals = [x for x in vals if x is not None]
    return statistics.fmean(vals) if vals else None


def failed(leg) -> list[str]:
    """4.1절 1 ~ 4번 실패 코드."""
    out = []
    # 끊긴 구간은 bag에 끝 상태가 없으면(LINK_LOST) 모름(6.4)이지 실패가 아니다. CANCELED · ABORTED가 있으면 실패(5절)
    if leg.get("status") != "SUCCEEDED" and not (leg.get("link_lost") and leg.get("status") == "LINK_LOST"):
        out.append("S1")
    if leg.get("s2"):
        out.append("S2")
    if (leg.get("stall_far_s") or 0.0) >= STALL_S:
        out.append("S3")
    if leg.get("s4"):
        out.append("S4")
    return out


def discard_reason(leg) -> str | None:
    """5절 D1 · D4 · D5. 실패가 있으면 버리지 않는다(None)."""
    if failed(leg):
        return None
    if leg.get("d1_note") and leg.get("d1_bag"):
        return "D1"
    if leg.get("d4_note"):
        return "D4"
    if leg.get("selection_ok") is False:
        return "D5"
    return None


def order_failed(o) -> list[str]:
    """R2 주문 하나의 4.1절 1 ~ 4번 실패 코드. goal 구간 상태는 SUCCEEDED만 성공."""
    out = []
    if not o.get("no_bag") and (not o.get("shipped_at_p1") or any(g != "SUCCEEDED" for g in o.get("goal_status") or [])):
        out.append("S1")
    if o.get("s2"):
        out.append("S2")
    if any((g or 0) >= STALL_S for g in o.get("stall_far_s") or []):
        out.append("S3")
    if o.get("s4"):
        out.append("S4")
    return out


def counted_legs(stack: dict) -> tuple[list[dict], list[dict], list[str]]:
    """스택의 세는 구간, 버린 구간, 기록 줄. 출발 구간(counted 0)은 넣지 않는다."""
    notes = []
    main = [x for x in stack["legs"] if x.get("counted") and not x.get("redo_of")]
    redo = [x for x in stack["legs"] if x.get("counted") and x.get("redo_of")]
    kept, dropped = [], []
    holes = {}  # (짝, 방향) -> 버린 구간
    # D6(5절): 쓰로틀 비트를 본 묶음과 그 뒤 구간을 모두 버린다(실패는 버리지 않는다)
    d6 = [int(x["idx"]) for x in stack["legs"] if x.get("d6_note")]
    d6_from = min(d6) if d6 else None
    if d6_from is not None:
        notes.append(f"{stack['tag']}: D6(쓰로틀) 구간 {d6_from}부터 끝까지 버린다")

    def why_of(leg):
        if leg.get("link_lost") and not failed(leg):  # D5 통신 오류. 실패 근거가 있으면 버리지 않는다(5절)
            return "D5"
        if d6_from is not None and int(leg["idx"]) >= d6_from and not failed(leg):
            return "D6"
        return discard_reason(leg)
    for leg in main:
        why = why_of(leg)
        if leg.get("d1_note") and not leg.get("d1_bag") and not failed(leg):
            notes.append(f"{stack['tag']} 구간 {leg['idx']}: D1 메모가 있지만 bag에서 보이지 않아 버리지 않는다")
        if why:
            dropped.append({**leg, "discard": why})
            holes[(str(leg["pair"]), leg["leg"])] = leg
        else:
            kept.append(leg)
    for leg in redo:
        key = (str(leg["redo_of"]), leg["leg"])
        if key in holes and holes[key]["controller"] == leg["controller"]:
            why = why_of(leg)
            if why:
                dropped.append({**leg, "discard": why})
                notes.append(f"{stack['tag']} 구간 {leg['idx']}: 다시 돌기 구간도 {why}로 버린다")
            else:
                kept.append(leg)
            del holes[key]
        else:
            notes.append(f"{stack['tag']} 구간 {leg['idx']}: 짝 {leg['redo_of']}의 그 방향 구간을 버리지 않아 다시 돌기 구간은 세지 않는다")
            if failed(leg):
                kept.append(leg)  # 실패는 버리지 않는다: 세지 않는 다시 돌기라도 실패면 센다
                notes.append(f"{stack['tag']} 구간 {leg['idx']}: 다시 돌기 구간의 실패 {failed(leg)}는 센다")
    return kept, dropped, notes


def c2_check(summaries: list[dict | None]):
    """요약 줄 여럿(스택마다)을 합친 C2. 하나라도 없으면 None(모름)."""
    if not summaries or any(s is None or not s.get("calls") for s in summaries):
        return None, {"known": False}
    calls = sum(s["calls"] for s in summaries)
    mean_us = sum(s["predict_us_mean"] * s["calls"] for s in summaries) / calls
    over = sum(s["predict_over_500us"] for s in summaries)
    ok = mean_us <= PRED_MEAN_US and over <= PRED_OVER_FRAC * calls
    return ok, {"known": True, "calls": calls, "predict_us_mean": mean_us, "predict_over_500us": over,
                "over_frac": over / calls}


def c2_stacks(groups: dict[str, list[dict | None]]):
    """C2 범위: 스택 전체. 스택마다 그 스택 프로세스(R2는 주문마다 하나) 요약 줄을 합쳐(calls 합, 평균은 calls 가중,
    0.5 ms 초과 수 합) 따로 잰다. 한 스택이라도 넘으면 False, 아니면 한 스택이라도 모르면 None."""
    per = {tag: c2_check(sums) for tag, sums in groups.items()}
    oks = [ok for ok, _ in per.values()]
    if not oks:
        ok = None
    elif any(o is False for o in oks):
        ok = False
    elif any(o is None for o in oks):
        ok = None
    else:
        ok = True
    return ok, {"scope": C2_SCOPE, "stacks": {tag: v for tag, (_, v) in per.items()}}


def c1_check(values: list[float], stopped: bool):
    """50 ms 초과로 멈췄으면 False. 값이 없으면 None(자료가 빠짐, 6절 4번)."""
    p95 = nearest_rank_p95(values)
    over = sum(v > OVER_MS for v in values)
    if stopped:
        ok = False
    elif p95 is None:
        ok = None
    else:
        ok = p95 <= P95_MAX and over == 0
    return ok, {"n": len(values), "p95": p95, "over_50ms": over, "stopped_over_slow": stopped}


def stack_valid(stack: dict) -> list[str]:
    """6절 3번: 스택이 유효하지 않은 까닭(없으면 빈 목록)."""
    bad = []
    if stack.get("param_ok") is not True:
        bad.append("2.2절 파라미터 확인 없음 또는 다름")
    return bad + g_process_valid(stack)


def g_process_valid(stack: dict) -> list[str]:
    """6절 3번의 예측 비율 · 정착 표시(G를 몬 프로세스 하나: R1 스택, R2 G 주문)."""
    bad = []
    s = stack.get("summary")
    if s and s.get("calls"):
        if s["predicted"] < PRED_MIN * s["calls"]:
            bad.append(f"predicted {s['predicted']} < calls {s['calls']}의 90 %")
        if s["unknown_cmd"] > UNKNOWN_MAX * s["calls"]:
            bad.append(f"unknown_cmd {s['unknown_cmd']} > calls {s['calls']}의 5 %")
    else:
        n_c, n_p = stack.get("compute_count_g") or 0, stack.get("pred_count") or 0
        if n_c == 0 or n_p < PRED_MIN * n_c:
            bad.append(f"delay_comp_pred {n_p} < compute_ms {n_c}의 90 %")
    ss = stack.get("settle_summary")
    if ss:
        if not ss.get("settles"):
            bad.append("정착 요약 줄 settles 0")
    elif not stack.get("settle_cmd_n"):
        bad.append("정착 표시 없음(요약 줄 없고 bag에 정착 명령 없음)")
    return bad


def settle_timeout_stop(stack: dict) -> bool:
    ss = stack.get("settle_summary")
    return bool(ss) and ss.get("timeouts", 0) > ss.get("settles", 0) / 2


def q_values(legs: list[dict]) -> dict:
    n = len(legs)
    return {
        "n": n,
        "q1": mean([x["q1_overshoot"] for x in legs]),
        "q2": mean([x["rot_odom_s"] for x in legs]),
        "q3": mean([None if x["hes_s"] is None or x["low_v_s"] is None else x["hes_s"] + x["low_v_s"] for x in legs]),
        "q4": mean([x["q4_wobble"] for x in legs]),
        # 값이 없는 구간(실패라 센 끊긴 구간)은 합에서 뺀다. 자료가 빠진 것은 6.4로 따로 낸다
        "q5_sum": sum(x["missed"] for x in legs if x["missed"] is not None),
        "q5": mean([x["missed"] for x in legs]),
        "n_handoff": sum(x["n_handoff"] for x in legs if x["n_handoff"] is not None),
        "reint": mean([x.get("reint_s") for x in legs]),
        "cli_s": {d: mean([x.get("cli_s") for x in legs if x["leg"] == d]) for d in DIRS},
    }


def wins(x: dict, r: dict) -> dict:
    """4.2절 W1 ~ W6. 값이 없으면 그 항목은 False."""
    def le(a, b):
        return a is not None and b is not None and a <= b

    def lt(a, b):
        return a is not None and b is not None and a < b
    w = {
        "W1": le(x["q1"], r["q1"]),
        "W2": le(x["q2"], None if r["q2"] is None else r["q2"] * 1.1),
        "W3": le(x["q3"], None if r["q3"] is None else r["q3"] + 0.5),
        "W4": le(x["q4"], r["q4"]),
        "W5": le(x["q5_sum"], None if r["q5"] is None else r["q5"] * LEGS_X + 3),
        "W6": any(lt(x[k], r[k]) for k in ("q1", "q2", "q3", "q4", "q5")),
    }
    w["all"] = all(w.values())
    return w


def judge(r1: list[dict], r2: list[dict] | None = None) -> dict:
    out = {"notes": [], "excluded_stacks": [], "candidates": {}, "rpp": {}}
    stacks, d2_stacks = [], []
    for s in r1:
        if s.get("d2") == "bad":
            out["excluded_stacks"].append(s["tag"])
            out["notes"].append(f"{s['tag']}: D2(줄자 차이 0.05 m 넘음)로 스택 전부 세지 않는다(실패 · 접촉은 센다)")
            d2_stacks.append(s)
            continue
        stacks.append(s)
    # 5절 "버리지 않는 것": D2로 뺀 스택의 실패(S1 ~ S4)도 안전 판정에 넣는다
    d2_fail = [x for s in d2_stacks for x in s["legs"] if x.get("counted") and failed(x)]
    per = {}
    for s in stacks:
        kept, dropped, notes = counted_legs(s)
        out["notes"] += notes
        per[s["tag"]] = (s, kept, dropped)
    # 50 ms 초과로 멈춘 후보와 건너뛴 스택(0절 10번, 6절 1번 단서)
    stopped = {c: any(s.get("over_slow_stop") for s in stacks if cand_of(s["stack"]) == c) for c in CANDS}
    present = {c: sorted({s["stack"] for s in stacks if cand_of(s["stack"]) == c}) for c in CANDS}
    rpp_legs = [x for s, kept, _ in per.values() for x in kept if x["controller"] == RPP]
    rpp_fail = sorted({f"{x['idx']}:{','.join(failed(x))}" for x in rpp_legs if failed(x)}
                      | {f"D2 스택 {x['idx']}:{','.join(failed(x))}" for x in d2_fail if x["controller"] == RPP})
    rq = q_values(rpp_legs)
    out["rpp"] = {**rq, "failures": rpp_fail}
    timeout_stop = [s["tag"] for s in stacks if settle_timeout_stop(s)]
    if timeout_stop:
        out["notes"].append(f"정착 시간 초과가 settles의 절반을 넘은 스택: {timeout_stop}(5절)")
    r2_by = {c: [o for s in (r2 or []) if cand_of(s["stack"]) == c for o in s["orders"]] for c in CANDS}
    r2_rpp = [o for s in (r2 or []) for o in s["orders"] if o["controller"] == RPP]
    # R2 RPP 실패(6절 6번)와 세는 RPP 주문(Nav2 goal 구간이 bag에 있는 것)
    r2_rpp_fail = [f"{o.get('order_tag', '?')}:{','.join(order_failed(o))}" for o in r2_rpp if order_failed(o)]
    r2_rpp_n = sum(1 for o in r2_rpp if len(o.get("goal_status") or []) == R2_GOALS_PER_ORDER)
    # goal 구간 수가 2가 아닌 RPP 주문은 정상 8건이 따로 있어도 자료가 빠진 것이다(6절 4번, 두 후보 모두)
    r2_rpp_bad_goals = [o.get("order_tag", "?") for o in r2_rpp
                        if len(o.get("goal_status") or []) != R2_GOALS_PER_ORDER]
    # 5절 정착 시간 초과는 R2 G 주문의 요약 줄에도 같은 규칙(6절 5번)
    r2_timeout = [o.get("order_tag", s.get("tag")) for s in (r2 or []) for o in s["orders"]
                  if o["controller"] == G and settle_timeout_stop(o)]
    if r2_timeout:
        out["notes"].append(f"R2 정착 시간 초과가 settles의 절반을 넘은 주문: {r2_timeout}(5절)")

    for c, names in CANDS.items():
        mine = [(s, kept, dropped) for s, kept, dropped in per.values() if s["stack"] in names]
        xl = [x for _, kept, _ in mine for x in kept if x["controller"] == G]
        xall = [x for s, _, _ in mine for x in s["legs"] if x["controller"] == G and x.get("counted")]
        xd2 = [x for s in d2_stacks if s["stack"] in names for x in s["legs"]
               if x["controller"] == G and x.get("counted")]
        xs = xl + [x for x in xd2 if failed(x)]  # D2 스택의 실패도 센다
        safety, reasons = {}, []
        # S1 ~ S4 (R1)
        safety["S1_r1"] = not any("S1" in failed(x) for x in xs)
        safety["S2_r1"] = not any(x.get("s2") for x in xall + xd2)  # 버린 구간 · 다시 돌기 · D2 스택 접촉도 센다
        safety["S3_r1"] = not any((x.get("stall_far_s") or 0) >= STALL_S for x in xs)
        safety["S4_r1"] = not any(x.get("s4") for x in xs)
        c1, c1v = c1_check([v for x in xl for v in x.get("compute_ms", [])], stopped[c])
        safety["C1_r1"] = c1
        c2, c2v = c2_stacks({s["tag"]: [s.get("summary")] for s, _, _ in mine})
        safety["C2_r1"] = c2
        # R2
        orders = r2_by[c]
        xo = [o for o in orders if o["controller"] == G]
        xo_goals = sum(len(o.get("goal_status") or []) for o in xo)
        xo_n = sum(1 for o in xo if len(o.get("goal_status") or []) == R2_GOALS_PER_ORDER)
        no_goal = [o.get("order_tag", "?") for o in xo if not o.get("goal_status")]
        bad_goals = [o.get("order_tag", "?") for o in xo
                     if o.get("goal_status") and len(o["goal_status"]) != R2_GOALS_PER_ORDER]
        no_odom = [o.get("order_tag", "?") for o in xo + r2_rpp
                   if any(g is None for g in o.get("stall_far_s") or [])]
        # 6절 2번: 주문 4건이고 Nav2 goal 구간 8개, RPP 주문 8건
        r2_done = (xo_n >= R2_ORDERS_X and xo_goals >= R2_ORDERS_X * R2_GOALS_PER_ORDER
                   and r2_rpp_n >= R2_ORDERS_RPP)
        c1r2v = c2r2v = None
        if xo:
            # goal 구간이 bag에 없는 주문은 성공으로 치지 않는다(아래 6.4 판정 못 함)
            s1 = [bool(o.get("shipped_at_p1")) and all(g == "SUCCEEDED" for g in o.get("goal_status") or [])
                  for o in xo if not o.get("no_bag")]  # bag 없는 주문은 성공도 실패도 아니다(아래 6.4)
            safety["S1_r2"] = False if not all(s1) else (None if no_goal else True)
            safety["S2_r2"] = not any(o.get("s2") for o in orders if o["controller"] == G)
            safety["S3_r2"] = not any((g or 0) >= STALL_S for o in xo for g in o.get("stall_far_s") or [])
            safety["S4_r2"] = not any(o.get("s4") for o in xo)
            c1r2, c1r2v = c1_check([v for o in xo for v in o.get("compute_ms", [])],
                                   any(o.get("over_slow_stop") for o in orders))
            safety["C1_r2"] = c1r2
            # RPP 주문 프로세스는 G를 부르지 않아 예측이 없다(calls 0): G 주문 프로세스의 요약 줄만 합친다
            c2r2, c2r2v = c2_stacks({s.get("tag", s["stack"]): [o.get("summary") for o in s["orders"] if o["controller"] == G]
                                     for s in (r2 or []) if cand_of(s["stack"]) == c
                                     and any(o["controller"] == G for o in s["orders"])})
            safety["C2_r2"] = c2r2
        fail = [k for k, v in safety.items() if v is False]
        unsure = []
        # 6절
        n_dir = {d: sum(x["leg"] == d for x in xl) for d in DIRS}
        other = "na" if c == "ga" else "ga"
        skipped_other = stopped[other] and len(present[other]) < 2
        rpp_need = LEGS_RPP_SKIP if skipped_other else LEGS_RPP
        if len(xl) < LEGS_X or any(n < LEGS_X // 2 for n in n_dir.values()):
            unsure.append(f"6.1 X 세는 구간 {len(xl)}(방향 {n_dir}) < 12(방향마다 6)")
        if len(rpp_legs) < rpp_need:
            unsure.append(f"6.1 RPP 세는 구간 {len(rpp_legs)} < {rpp_need}")
        for s, _, _ in mine:
            bad = stack_valid(s)
            if bad:
                unsure.append(f"6.3 스택 {s['tag']} 유효하지 않음: {'; '.join(bad)}")
        for s in (r2 or []):
            if cand_of(s["stack"]) != c:
                continue
            for o in s["orders"]:
                if o.get("param_ok") is not True:
                    unsure.append(f"6.3 R2 주문 {o.get('order_tag', s.get('tag'))}: 2.2절 파라미터 확인 없음 또는 다름")
                if o["controller"] == G:
                    bad = g_process_valid(o)
                    if bad:
                        unsure.append(f"6.3 R2 주문 {o.get('order_tag', s.get('tag'))} 유효하지 않음: {'; '.join(bad)}")
        no_bag = [o.get("order_tag", "?") for o in xo + r2_rpp if o.get("no_bag")]
        if no_bag:
            unsure.append(f"6.4 R2 bag 없는 주문 {no_bag}: 판 줄은 있으나 bag이 없어 판정하지 못한다")
        if no_goal:
            unsure.append(f"6.4 R2 주문 {no_goal}: Nav2 goal 구간이 bag에 없다")
        if bad_goals:
            unsure.append(f"6.4 R2 주문 {bad_goals}: goal 구간 수가 {R2_GOALS_PER_ORDER}가 아니다")
        if r2_rpp_bad_goals:
            unsure.append(f"6.4 R2 RPP 주문 {r2_rpp_bad_goals}: goal 구간 수가 {R2_GOALS_PER_ORDER}가 아니다")
        if no_odom:
            unsure.append(f"6.4 R2 주문 {no_odom}: goal 구간에 odom이 없어 10 s 멈춤을 모른다")
        if r2_timeout:
            unsure.append(f"6.5 R2 정착 시간 초과(timeouts > settles/2): {r2_timeout}")
        # 근거 없이 끊긴 구간(D5): 후보 구간은 그 후보 스택에서, RPP 구간은 두 후보가 함께 쓰므로 모든 스택에서
        lost = [f"{s['tag']}:{x['idx']}" for s in stacks for x in s["legs"]
                if x.get("link_lost") and not failed(x)
                and (x["controller"] == RPP or (x["controller"] == G and s["stack"] in names))]
        if lost:
            unsure.append(f"6.4 연결이 끊겨 끝을 모르는 구간: {lost}")
        if r2_rpp_fail:
            unsure.append(f"6.6 R2 RPP 실패: {r2_rpp_fail}")
        if c1 is None:
            unsure.append("6.4 C1 R1 계산 시간 자료가 없다(compute_ms 없음)")
        if xo and safety.get("C1_r2") is None:
            unsure.append("6.4 C1 R2 계산 시간 자료가 없다(compute_ms 없음)")
        if len({s["stack"] for s, _, _ in mine}) < 2 and not stopped[c]:
            unsure.append(f"6.1 스택 {[s['stack'] for s, _, _ in mine]}만 있다")
        missing = [x["idx"] for x in xl + rpp_legs if not x.get("data_ok", True)]
        if missing:
            unsure.append(f"6.4 자료가 빠진 세는 구간: {missing}")
        xq = q_values(xl)
        if xq["n_handoff"] < 2 or rq["n_handoff"] < 2:
            unsure.append(f"6.4 넘김 수 X {xq['n_handoff']} · RPP {rq['n_handoff']} 가운데 2개 미만")
        if c2 is None:
            unsure.append("6.4 C2 예측 계산 시간을 모른다(요약 줄 없음)")
        if xo and safety.get("C2_r2") is None:
            unsure.append("6.4 R2 C2 예측 계산 시간을 모른다(요약 줄 없음)")
        if timeout_stop:
            unsure.append(f"6.5 정착 시간 초과로 남은 스택을 돌지 않음: {timeout_stop}")
        if rpp_fail:
            unsure.append(f"6.6 RPP 실패: {rpp_fail}")
        w = wins(xq, rq)
        if fail:
            verdict = "탈락"
        elif unsure:
            verdict = "판정 못 함"
        elif w["all"]:
            verdict = "이김"
        else:
            verdict = "이기지 못함"
        # 넘김 수 견주기(판정 밖)
        handoff_cmp = []
        for s, _, _ in mine:
            ss = s.get("settle_summary") or {}
            nb = s.get("handoff_bag_total")
            if ss.get("handoffs") is not None and nb:
                diff = abs(ss["handoffs"] - nb)
                handoff_cmp.append({"tag": s["tag"], "summary_handoffs": ss["handoffs"], "bag_handoffs": nb,
                                    "unsure": diff > 0.2 * nb})
        cpu = mean([s.get("cpu_mean") for s, _, _ in mine])
        out["candidates"][c] = {
            "name": NAME[c], "stacks": [s["tag"] for s, _, _ in mine], "verdict": verdict,
            "safety": safety, "fail": fail, "unsure": unsure, "quality": xq, "wins": w,
            "c1_r1": c1v, "c2_r1": c2v, "c1_r2": c1r2v, "c2_r2": c2r2v,
            "r2_done": r2_done, "r2_orders": {"x": len(xo), "x_goals": xo_goals, "rpp": len(r2_rpp)},
            "dropped": [{"tag": s["tag"], "idx": x["idx"], "why": x["discard"]} for s, _, d in mine for x in d],
            "cpu_mean": cpu, "handoff_compare": handoff_cmp, "over_slow_stop": stopped[c],
        }
    out["decision"] = decide(out["candidates"])
    return out


def decide(cands: dict) -> dict:
    """4.3 · 4.4절."""
    win = [c for c in CANDS if cands[c]["verdict"] == "이김"]
    provisional = any(not cands[c]["r2_done"] for c in win) if win else False
    if not win:
        return {"result": "RPP 유지", "pick": None, "provisional": False, "why": "이긴 후보 없음"}
    if len(win) == 1:
        pick, why = win[0], "하나만 이김"
    else:
        ga, na = cands["ga"], cands["na"]
        q1 = na["quality"]["q1"] < ga["quality"]["q1"] or (
            na["quality"]["q1"] == ga["quality"]["q1"] and na["quality"]["reint"] is not None
            and ga["quality"]["reint"] is not None and na["quality"]["reint"] < ga["quality"]["reint"])
        p95 = (na["c1_r1"]["p95"] is not None and ga["c1_r1"]["p95"] is not None
               and na["c1_r1"]["p95"] <= ga["c1_r1"]["p95"] + 2.0)
        cpu = na["cpu_mean"] is not None and ga["cpu_mean"] is not None and na["cpu_mean"] <= ga["cpu_mean"] + 5.0
        pick = "na" if (q1 and p95 and cpu) else "ga"
        why = f"둘 다 이김, 4.4절: 1번 {q1} 2번 {p95} 3번 {cpu}"
    return {"result": f"기본 후보 {NAME[pick]}" + (" (잠정: R2 덜 돔)" if provisional else ""), "pick": pick,
            "provisional": provisional, "why": why}


def fmt(v):
    if v is None:
        return "-"
    if isinstance(v, float):
        return f"{v:.3f}"
    return str(v)


def to_md(res: dict) -> str:
    lines = ["# TT-74 실물 판정(자동)", "", f"- 결정: **{res['decision']['result']}** ({res['decision']['why']})"]
    r = res["rpp"]
    lines.append(f"- RPP 세는 구간 {r['n']}: Q1 {fmt(r['q1'])} Q2 {fmt(r['q2'])} Q3 {fmt(r['q3'])} Q4 {fmt(r['q4'])}"
                 f" Q5 합 {r['q5_sum']}, 실패 {r['failures'] or '없음'}")
    for c, v in res["candidates"].items():
        q = v["quality"]
        lines += ["", f"## {v['name']}: {v['verdict']}", f"- 스택 {v['stacks']}, 세는 구간 {q['n']}, 버린 구간 {v['dropped']}",
                  f"- 안전 {v['safety']}", f"- 판정 못 함 까닭 {v['unsure'] or '없음'}",
                  f"- C2 범위: {C2_SCOPE}(스택마다 그 스택 프로세스 요약 줄 전부, 버린 구간 · 다시 돈 구간 포함)",
                  f"- C1 R1 {v['c1_r1']}, C2 R1 {v['c2_r1']}, C1 R2 {v['c1_r2']}, C2 R2 {v['c2_r2']}",
                  f"- Q1 {fmt(q['q1'])} Q2 {fmt(q['q2'])} Q3 {fmt(q['q3'])} Q4 {fmt(q['q4'])} Q5 합 {q['q5_sum']},"
                  f" 넘김 {q['n_handoff']}, 재개입 {fmt(q['reint'])}, CPU {fmt(v['cpu_mean'])}",
                  f"- W {v['wins']}", f"- R2 주문 {v['r2_orders']}(다 돎 {v['r2_done']})",
                  f"- 넘김 수 견주기 {v['handoff_compare']}"]
    if res["notes"]:
        lines += ["", "## 기록"] + [f"- {n}" for n in res["notes"]]
    return "\n".join(lines) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--r1", nargs="+", required=True, type=Path)
    ap.add_argument("--r2", nargs="*", default=[], type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--md", type=Path)
    a = ap.parse_args(argv)
    load = lambda p: json.loads(p.read_text(encoding="utf-8"))  # noqa: E731
    res = judge([load(p) for p in a.r1], [load(p) for p in a.r2] or None)
    if a.out:
        a.out.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    md = to_md(res)
    if a.md:
        a.md.write_text(md, encoding="utf-8")
    sys.stdout.write(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
