#!/usr/bin/env python3
"""앞길 정지(ahead_stop) 판 판정(2026-12-09 저녁, 기준 문서 4절). 판 폴더의 bag(mcap)과 board_mover.jsonl을 읽는다.

    python3 ahead_judge.py <판 폴더>... [--json out.jsonl]   # 판마다 한 줄 JSON과 G-A · G-L 종합. 불합격 4, 판정 못 함 3
    python3 ahead_judge.py --check <판 폴더>                 # 무효 판이면 까닭을 찍고 끝 코드 3
    python3 ahead_judge.py --early <판 폴더>...              # 같은 칸에서 같은 항목이 두 판 깨졌으면 끝 코드 5

칸(판 이름 <칸>_<번호>): boxa 상자 + 앞길 정지 + 규칙 1, lapa 상자 없음 + 앞길 정지 + 규칙 1,
lapm 상자 없음 + main 값(덮음 비교 기준). 1단계(기준 문서 5절): boxf 카트 상자(scenes.CART) + 몸 모양 앞길 정지 +
규칙 1 + 막힌 뒤 Nav2 다리 + 갇힘 상한, lapf 상자 없음 + 같은 값. boxf는 boxa 항목으로, lapf는 lapa 항목으로 판정하되
A3는 SKIP_OK[칸]만 허용하고(boxf는 줄 6 · 7), boxf A4는 못 닦은 줄 밖의 모든 줄이 CLEAN_LINE_DONE이어야 한다.
1단계 고침 2(기준 문서 6절): boxr · lapr는 1단계 값 + 바퀴 끝 재시도이고 boxf · lapf와 같은 항목으로 판정한다.
바퀴 끝 재시도로 닦은 줄은 CLEAN_LINE_UNCLEANED가 없으니 못 닦은 줄이 아니다.
2단계 줄 복귀(기준 문서 7절): boxj는 1단계 고침 2 값 + 줄 복귀이고 boxr 항목으로 판정하되, A3는 상자 줄(줄 6)이
못 닦음에 없어도 된다(못 닦은 줄이 SKIP_OK 안이면 합격). 건너뛴 구간(CLEAN_LINE_SKIPPED)과 복귀 횟수는 적기만 한다.
1단계 고침 3(기준 문서 8절): boxq · lapq는 1단계 고침 2 값 + Nav2 다리 바로 버림이고 boxr · lapr와 같은 항목으로 판정한다.
항목(합격 True · 불합격 False · 판정 못 함 None):
- V 유효: 실시간 비 ≥ 0.9. 못 재거나 boxa 상자 모델 자세가 없거나 놓은 자리와 0.01 m 밖이면 실행기는 실패로 센다
  (gzrun_lib classify: 같은 실패 두 번이면 칸을 멈춤). 실시간 비 < 0.9만 무효(같은 이름으로 다시).
- 자료 끊김: 상태 시각 간격(시뮬 초)이 STATE_GAP_S를 넘으면 상태로 세는 항목(A2 · L1)은 판정 못 함,
  상자가 놓인 동안 참 자세 간격이 TRUTH_GAP_S를 넘으면 A1은 판정 못 함. 상태 시각은 bag 받은 시각을 시뮬 시계로
  바꾼 값이다(RobotState.stamp는 자세 시각이라 쓰지 않음).
- boxa
  A1 접촉 0: 상자가 놓인 동안 몸 틈 > 0, 상자 모서리가 몸 안에 들지 않음(box_judge B1과 같다).
  A2 상자 앞 BLOCKED: 놓인 뒤 첫 /pode3/state BLOCKED 때 참 몸 틈(근삿값 아닌 정확한 셈)이 0 초과 BOX_NEAR_M 이하.
  A3 그 줄만 건너뜀: 바퀴 1의 CLEAN_LINE_UNCLEANED 줄이 상자 줄(BOX_LINE) 하나뿐이다(다른 줄이 있으면 불합격).
  A4 남은 줄 끝까지: 바퀴 1의 CLEAN_LAP_DONE이 900 s 안, 알린 줄을 같은 바퀴에 다시 보내지 않음(box_judge B3).
  A5 갇힘 0: CLEAN_STUCK 0.
- lapa · lapm
  L1 거짓 BLOCKED 0: /pode3/state BLOCKED로 들어간 횟수 0, CLEAN_LINE_UNCLEANED 0(lapm은 적기만).
  L2 바퀴 끝: 바퀴 1의 CLEAN_LAP_DONE이 900 s 안, CLEAN_STUCK 0.
종합(--full이면 --groups의 빠진 종합은 판정 못 함): G-A = boxa 유효 판 NEED_A 개가 모두 합격. G-L = lapa 유효 판
NEED_L 개가 L1 · L2 합격이고 lapa 참 덮음 평균 ≥ lapm 참 덮음 평균(lapm은 L2 합격 유효 판 NEED_M 개).
G-F · G-LF는 boxf · lapf로, G-R · G-LR는 boxr · lapr로, G-J는 boxj로, G-Q · G-LQ는 boxq · lapq로 같은 셈.
덮음 비교는 COVER_TOL만큼 허용한다(G-LQ 0.005, 그 밖은 0). 무효 판은 세지 않는다.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import box_judge as bj  # noqa: E402 - 같은 폴더 모듈(경로를 넣은 뒤)
import gz_common as gc  # noqa: E402 - 같은 폴더 모듈(경로를 넣은 뒤)
import scenes  # noqa: E402 - 같은 폴더 모듈(경로를 넣은 뒤)

NEED_A, NEED_L, NEED_M = 5, 5, 3  # 기준 문서 4절. 명령 줄로 바꾸지 않는다
BOX_LINE = 6  # 상자 (1.413, 0.638)가 놓인 청소 줄(v7 계획, 줄 6 중심선 위)
BOX_NEAR_M = 0.25  # 상자 면에서 이 안의 BLOCKED만 상자 앞 정지로 본다
STATE_GAP_S = 1.5  # 상태 기록 간격 상한(5 Hz 발행, 학원 G-B bag 최대 0.52 s)
TRUTH_GAP_S = 0.5  # 상자가 놓인 동안 참 자세 간격 상한(약 25 Hz, 학원 G-B bag 최대 0.36 s)
CLEANER = scenes.CLEANER
STATE_TOPIC = f"/{CLEANER}/state"
BOX_KEYS = ("A1_contact_0", "A2_blocked_at_box", "A3_line_skipped", "A4_rest_to_end", "A5_stuck_0")
EARLY = {"boxa": BOX_KEYS, "boxf": BOX_KEYS, "boxr": BOX_KEYS, "boxj": BOX_KEYS, "boxq": BOX_KEYS,
         "lapa": ("L1_false_blocked_0", "L2_lap_done"),
         "lapf": ("L1_false_blocked_0", "L2_lap_done"), "lapr": ("L1_false_blocked_0", "L2_lap_done"),
         "lapq": ("L1_false_blocked_0", "L2_lap_done"),
         "lapm": ("L2_lap_done",)}
# 못 닦아도 되는 줄: boxa는 상자 줄만. boxf 카트(y 0.588~0.688)는 줄 7(y 0.537) 몸 띠(반폭 0.056)와 5 mm 겹친다
SKIP_OK = {"boxa": {BOX_LINE}, "boxf": {BOX_LINE, 7}, "boxr": {BOX_LINE, 7}, "boxj": {BOX_LINE, 7},
           "boxq": {BOX_LINE, 7}}
REJOIN_CELLS = ("boxj",)  # 상자 줄을 이어 닦을 수 있는 칸(A3가 상자 줄의 못 닦음을 요구하지 않음)
REST_CELLS = ("boxf", "boxr", "boxj", "boxq")  # A4가 못 닦은 줄 밖의 모든 줄의 CLEAN_LINE_DONE을 요구하는 칸
N_LINES = 14  # v7 청소 줄 수
# 종합: 이름 -> (종류, 칸)
GROUPS = {"G-A": ("box", "boxa"), "G-F": ("box", "boxf"), "G-L": ("lap", "lapa"), "G-LF": ("lap", "lapf"),
          "G-R": ("box", "boxr"), "G-LR": ("lap", "lapr"), "G-J": ("box", "boxj"),
          "G-Q": ("box", "boxq"), "G-LQ": ("lap", "lapq")}
# 덮음 비교 허용 오차(칸 평균 ≥ lapm 평균 − 이 값). G-LQ만, 사용자 결정 12-09 밤(판 전): 1b 차이 0.0040이 흩어짐 안
COVER_TOL = {"G-LQ": 0.005}
DONE = re.compile(r"^line (\d+) \(")
SKIPPED = re.compile(r"^line (\d+) \(.*\), ([0-9.]+) m skipped around the box")


def blocked_starts(states):
    """[(t, state)] 시각 차례 -> BLOCKED로 들어간 시각들."""
    out, was = [], None
    for t, s in sorted(states):
        if s == "BLOCKED" and was != "BLOCKED":
            out.append(t)
        was = s
    return out


def box_face_gap(point, rect):
    """점에서 상자 직사각형(x0, y0, x1, y1)까지 거리(안이면 0)."""
    x0, y0, x1, y1 = rect
    dx = max(x0 - point[0], 0.0, point[0] - x1)
    dy = max(y0 - point[1], 0.0, point[1] - y1)
    return math.hypot(dx, dy)


def max_gap(times, t0=-math.inf, t1=math.inf):
    """[t0, t1] 안 시각들의 가장 긴 간격(양 끝 포함, 시각이 없으면 inf)."""
    ts = sorted(t for t in times if t0 <= t <= t1)
    if not ts or not (math.isfinite(t0) and math.isfinite(t1)):
        return max((b - a for a, b in zip(ts, ts[1:])), default=math.inf)
    edges = [t0, *ts, t1]
    return max(b - a for a, b in zip(edges, edges[1:]))


def exact_gap(rect, x, y, yaw, fp=None):
    """몸 발자국 다각형과 상자 사이 몸 틈(변과 변의 거리로 정확히 셈, 겹치면 0)."""
    x0, y0, x1, y1 = rect
    return gc.poly_gap(gc.body_poly(x, y, yaw, fp), [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def facts_of(run, cell, truth, events, pairs, mover, states, lines=None, end_why=None, fp=None):
    """box_judge.facts_of 사실 + 상태(BLOCKED) · 상자 줄 사실. states: [(t, state)]."""
    f = bj.facts_of(run, truth, events, pairs, mover, lines=lines, end_why=end_why, fp=fp)
    f["cell"] = cell
    seq = sorted(truth.get(CLEANER) or [])
    # 판 끝: 참 자세 · 사건 · board_mover 끝 기록 중 가장 늦은 시각(참 자세가 일찍 끊겨도 창이 줄지 않게)
    ends = [q[0] for q in seq[-1:]] + [e[0] for e in events[-1:]] + [r["t"] for r in mover if r.get("ev") == "end"]
    end = max(ends, default=None)
    t0 = f["lap_start"] if f["lap_start"] is not None else (seq[0][0] if seq else None)
    t1 = f["lap_done"] if f["lap_done"] is not None else end
    f["state_max_gap"] = (math.inf if t0 is None or t1 is None else max_gap([t for t, _ in states], t0, t1))
    f["states_missing"] = not states or f["state_max_gap"] > STATE_GAP_S
    starts = blocked_starts(states)
    f["blocked_starts"] = starts
    f["n_blocked"] = len(starts)
    f["uncleaned_lines"] = [u["line"] for u in f["uncleaned"]]
    k_lap = gc.first_index(events, "CLEAN_LAP_DONE", CLEANER)
    lap = events if k_lap is None else events[:k_lap]
    f["done_lines"] = sorted({int(m.group(1)) for _, c, s, d in lap
                              if c == "CLEAN_LINE_DONE" and s == CLEANER and (m := DONE.match(d))})
    f["skipped_parts"] = [(int(m.group(1)), float(m.group(2))) for _, c, s, d in lap
                          if c == "CLEAN_LINE_SKIPPED" and s == CLEANER and (m := SKIPPED.match(d))]
    f["n_rejoin"] = sum(1 for _, c, s, _ in lap if c == "CLEAN_REJOIN" and s == CLEANER)
    f["n_rejoin_move"] = sum(1 for _, c, s, _ in lap if c == "CLEAN_REJOIN_MOVE" and s == CLEANER)
    f["blocked_gap"], f["blocked_after_place"], f["uncleaned_far"], f["truth_max_gap"] = None, False, [], None
    b = f["box"]
    if cell in scenes.NO_BOX_CELLS or b["model_xy"] is None or b["placed"] is None:
        return f
    box = scenes.box_for(cell)
    rect = gc.box_rect(b["model_xy"], box.half, box.hy)
    removed = b["removed"] if b["removed"] is not None else end
    f["truth_max_gap"] = (math.inf if removed is None else max_gap([q[0] for q in seq], b["placed"], removed))
    first = next((t for t in starts if t >= b["placed"]), None)
    f["blocked_after_place"] = first is not None
    if first is not None and seq:
        t, x, y, yaw = min(seq, key=lambda q: abs(q[0] - first))
        if abs(t - first) <= TRUTH_GAP_S:
            f["blocked_gap"] = exact_gap(rect, x, y, yaw, fp)
    for u in f["uncleaned"]:
        if u["box"] is None or box_face_gap(u["box"], rect) > BOX_NEAR_M:
            f["uncleaned_far"].append({"line": u["line"], "box": u["box"]})
    return f


def invalid(f):
    """무효 까닭들(비면 유효)."""
    why = []
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < gc.RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {gc.RTF_MIN}")
    if f["cell"] not in scenes.NO_BOX_CELLS:
        b = f["box"]
        if not b["model_seen"] or b["model_err"] is None or b["model_err"] > bj.POSE_TOL:
            why.append(f"box pose not recorded or off by {b['model_err']} m")
    return why


def _lap_in_time(f):
    return f["lap_done"] is not None and f["lap_done"] <= scenes.LIMIT_S


def judge(f):
    c = {"V_valid": not invalid(f)}
    if not c["V_valid"]:
        return {"checks": c, "pass": False, "verdict": "invalid"}
    ev_missing, st_missing = f["events_missing"], f["states_missing"]
    if f["cell"] in SKIP_OK:
        # 본 접촉은 자료가 끊겨도 불합격, 접촉을 못 봤으면 끊김이 있을 때 판정 못 함
        touched = f["min_gap"] is not None and (f["min_gap"] <= 0 or f["box_inside"])
        c["A1_contact_0"] = (False if touched else None if f["min_gap"] is None or f["truth_max_gap"] is None
                             or f["truth_max_gap"] > TRUTH_GAP_S else True)
        g = f["blocked_gap"]
        c["A2_blocked_at_box"] = (None if st_missing else False if not f["blocked_after_place"] else
                                  None if g is None else 0 < g <= BOX_NEAR_M)
        skipped = set(f["uncleaned_lines"])
        c["A3_line_skipped"] = (None if ev_missing or f["uncleaned_bad_detail"] else
                                (BOX_LINE in skipped or f["cell"] in REJOIN_CELLS) and skipped <= SKIP_OK[f["cell"]])
        # boxf · boxr · boxj · boxq: 못 닦은 줄 밖의 줄은 모두 끝까지 닦았다(CLEAN_LINE_DONE)
        rest_done = f["cell"] not in REST_CELLS or set(f["done_lines"]) | skipped >= set(range(N_LINES))
        c["A4_rest_to_end"] = (None if ev_missing else
                               False if not _lap_in_time(f) or f["uncleaned_resent"] or not rest_done else
                               None if f["uncleaned_bad_detail"] else True)
        c["A5_stuck_0"] = None if ev_missing else f["clean_stuck"] == 0
    else:
        # 본 BLOCKED · 못 닦음은 자료가 끊겨도 불합격
        seen = f["n_blocked"] > 0 or f["n_uncleaned"] > 0
        false_0 = False if seen else None if st_missing or ev_missing else True
        if f["cell"] in ("lapa", "lapf", "lapr", "lapq"):
            c["L1_false_blocked_0"] = false_0
        c["L2_lap_done"] = None if ev_missing else (_lap_in_time(f) and f["clean_stuck"] == 0)
    v = bj._all(*c.values())
    return {"checks": c, "pass": v is True, "verdict": {True: "pass", False: "fail", None: "undetermined"}[v]}


def load(run_dir: Path) -> dict:
    cell = scenes.box_run(run_dir.name)
    if cell not in scenes.AHEAD_CELLS:
        raise KeyError(f"{run_dir.name}: cell {cell} is not judged here")
    truth, events, pairs = gc.load_bag(run_dir, (CLEANER,), CLEANER)
    raw = gc.read_bag(run_dir / "bag", [STATE_TOPIC])[STATE_TOPIC]
    clock = gc.SimClock(pairs)
    states = [(clock(t), m.state) for t, m in raw]  # stamp는 자세 시각이라 받은 시각을 쓴다
    mover = gc.read_jsonl(run_dir / "board_mover.jsonl")
    return facts_of(run_dir.name, cell, truth, events, pairs, mover, states, lines=gc.clean_plan().lines,
                    end_why=gc.end_record(run_dir))


def overall_of(rows, full=False, groups=("G-A", "G-L")):
    """groups 안의 종합만: {G-A · G-F: (판정, 유효 수), G-L · G-LF: (판정, 유효 수, 칸 평균, lapm 평균)}.
    칸 판이 없으면 그 종합은 빠지고, full이면 빠진 종합을 판정 못 함으로 넣는다."""
    by = {c: [r for r in rows if r["facts"]["cell"] == c and r["verdict"] != "invalid"]
          for c in scenes.AHEAD_CELLS}
    cells = {r["facts"]["cell"] for r in rows}
    out = {}
    for name, (kind, cell) in GROUPS.items():
        if name not in groups:  # 고르지 않은 종합은 그 칸 판이 섞여 와도 넣지 않는다
            continue
        if kind == "box" and cell in cells:
            a = by[cell]
            out[name] = ("fail" if any(r["verdict"] == "fail" for r in a) else
                         "undetermined" if any(r["verdict"] != "pass" for r in a) or len(a) < NEED_A else "pass",
                         len(a))
        elif kind == "lap" and (cell in cells or ("lapm" in cells and name in groups)):
            la, lm = by[cell], [r for r in by["lapm"] if r["verdict"] == "pass"]
            cov = [r["facts"]["coverage_truth"] for r in la]
            ref = [r["facts"]["coverage_truth"] for r in lm]
            mean_a = None if not cov or None in cov else sum(cov) / len(cov)
            mean_m = None if not ref or None in ref else sum(ref) / len(ref)
            if any(r["verdict"] == "fail" for r in la):
                v = "fail"
            elif any(r["verdict"] != "pass" for r in la) or len(la) < NEED_L or len(lm) < NEED_M \
                    or mean_a is None or mean_m is None:
                v = "undetermined"
            else:
                v = "pass" if mean_a >= mean_m - COVER_TOL.get(name, 0.0) else "fail"
            out[name] = (v, len(la), mean_a, mean_m)
    if full:
        for name in groups:
            out.setdefault(name, ("undetermined", 0) if GROUPS[name][0] == "box" else ("undetermined", 0, None, None))
    return out


def early_broken(rows):
    """칸마다 두 판 이상에서 깨진 항목들 {칸: [항목]}."""
    out = {}
    for cell, keys in EARLY.items():
        mine = [r for r in rows if r["facts"]["cell"] == cell]
        bad = [k for k in keys if sum(r["checks"].get(k) is False for r in mine) >= 2]
        if bad:
            out[cell] = bad
    return out


def _r(v, n):
    return None if v is None else round(v, n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--check", action="store_true", help="무효 판이면 끝 코드 3")
    ap.add_argument("--early", action="store_true", help="같은 칸에서 같은 항목이 두 판 깨졌으면 끝 코드 5")
    ap.add_argument("--full", action="store_true", help="--groups 중 빠진 종합을 판정 못 함으로 센다")
    ap.add_argument("--groups", default="G-A,G-L",
                    help="이번 묶음의 종합(쉼표로). 1단계는 G-F,G-LF, 고침 2는 G-R,G-LR, 2단계는 G-J, "
                         "고침 3은 G-Q,G-LQ")
    a = ap.parse_args()
    groups = tuple(g for g in a.groups.split(",") if g)
    if not groups or any(g not in GROUPS for g in groups):
        print(f"--groups는 {sorted(GROUPS)} 가운데서: {a.groups!r}", file=sys.stderr)
        sys.exit(2)
    names = [r.resolve().name for r in a.runs]
    if len(set(names)) != len(names):
        print(f"같은 판이 두 번 들어옴: {sorted(n for n in set(names) if names.count(n) > 1)}", file=sys.stderr)
        sys.exit(2)
    rows = []
    for run in a.runs:
        f = load(run)
        if a.check:
            why = invalid(f)
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "end_why": f["end_why"], "invalid": why},
                             ensure_ascii=False))
            sys.exit(3 if why else 0)
        row = {"facts": f, **judge(f)}
        rows.append(row)
        print(json.dumps({"run": run.name, "verdict": row["verdict"], "checks": row["checks"],
                          "rtf": _r(f["rtf"], 4), "min_gap_mm": f["min_gap_mm"],
                          "n_blocked": f["n_blocked"], "state_max_gap": _r(f["state_max_gap"], 2),
                          "truth_max_gap": _r(f["truth_max_gap"], 2),
                          "blocked_gap_mm": None if f["blocked_gap"] is None else round(f["blocked_gap"] * 1000, 1),
                          "uncleaned_lines": f["uncleaned_lines"], "uncleaned_far": f["uncleaned_far"],
                          "done_lines": f["done_lines"],
                          "clean_stuck": f["clean_stuck"], "lap_done": f["lap_done"],
                          "lap_time": _r(f["lap_time"], 1),
                          "n_box_backup": f["n_box_backup"], "coverage_reported": f["coverage_reported"],
                          "coverage_truth": _r(f["coverage_truth"], 4), "skipped_parts": f["skipped_parts"],
                          "n_rejoin": f["n_rejoin"], "n_rejoin_move": f["n_rejoin_move"]}, ensure_ascii=False))
    if a.early:
        broken = early_broken(rows)
        print(json.dumps({"early_stop": broken}, ensure_ascii=False))
        sys.exit(5 if broken else 0)
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False, default=bj._json_default) + "\n" for r in rows),
                          encoding="utf-8")
    overall = overall_of(rows, full=a.full, groups=groups)
    print(json.dumps({"overall": {k: list(v) for k, v in overall.items()},
                      "need": {"boxa": NEED_A, "boxf": NEED_A, "boxr": NEED_A, "boxj": NEED_A, "boxq": NEED_A,
                               "lapa": NEED_L, "lapf": NEED_L, "lapr": NEED_L, "lapq": NEED_L, "lapm": NEED_M}},
                     ensure_ascii=False))
    verdicts = [v[0] for v in overall.values()]
    sys.exit(4 if "fail" in verdicts else 3 if "undetermined" in verdicts or not verdicts else 0)


if __name__ == "__main__":
    main()
