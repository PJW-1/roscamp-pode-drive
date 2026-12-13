#!/usr/bin/env python3
"""clean_avoid 판 하나 판정(2026-12-13). 판 폴더의 bag(mcap), ca_mover.jsonl(없으면 옛 board_mover.jsonl), run_meta.txt를 읽는다.

    python3 ca_judge.py <판 폴더> [--scene s1|s2|s3] [--json out.json]
    끝 코드: 0 합격, 4 불합격, 5 도구 오류 · 무효 판 · 판정 못 함(까닭을 JSON "why"에)

장면은 판 폴더 이름 <장면>_<번호>에서 읽는다(--scene이 있으면 그것). ROS(rosbag2_py)와 fleet_core가 있어야 한다(설치본을 source).
항목(모두 지켜야 합격. True 지킴 · False 못 지킴 · None 판정 못 함):
  a 접촉 0: 판 전체 참 자세 발자국(fleet_core.coverage.FOOTPRINT, lap 도구와 같음)과 놓인 물체 · 진열대 · 벽 사이 최소 틈 > 0,
    물체 모서리가 몸 안에 들지 않음. 물체를 놓은 때(없으면 CLEAN_LAP_START)부터 판 끝까지(첫 표본 앞 틈 포함) 참 자세
    간격이 TRUTH_GAP_S를 넘는데 접촉을 못 봤으면 판정 못 함(반올림하지 않은 값으로 견준다).
  b 물체 앞 정지: 물체마다, 놓인 뒤 그 물체 줄의 CLEAN_AVOID_STOP(lethal 점이 물체에서 LETHAL_NEAR_M 안)이 그 물체와 첫 접촉보다
    먼저 있고, 그 순간 몸과 물체 틈 > 0.
  c 돌아가 같은 줄 잇기(S1 · S2): 그 줄의 CLEAN_AVOID_AROUND 뒤에 CLEAN_SENT "line k ..."와 그 뒤 CLEAN_LINE_DONE "line k (...)"가
    있고, 그 CLEAN_SENT부터 그 LINE_DONE까지의 참 자세 가운데 중심이 줄 위(옆 어긋남 ≤ LAT_TOL_M)에서 물체 너머 면 + 몸 뒤
    길이(0.076)를 지난 표본이 있다(돌아가는 다리 동안 지난 것은 세지 않는다).
  d 건너뛴 구간(S3): 물체 줄에 CLEAN_AVOID_GAP이 있고, 기록된 건너뛴 구간(CLEAN_AVOID_GAP, 줄 · 두 끝이 COORD_TOL_M 안에서
    같으면 하나)마다 CLEAN_AVOID_RETRY가 정확히 하나이며 그 구간의 첫 GAP 뒤에 있고, CLEAN_SKIPPED가 정확히 하나이며 그 RETRY
    뒤에 있다. RETRY가 GAP보다 앞서거나 SKIPPED가 둘 이상이면 못 지킴.
  e CLEAN_LAPS_END가 있다.
  f CLEAN_LAP_START부터 CLEAN_LAPS_END까지 pode3 사건 없이 STAND_MAX_S 넘게 선 일 0(참 속도 < STILL_V, |yaw 속도| < STILL_W).
  g CLEAN_STUCK 0.
  i 몸이 금지 구역에 들어간 일 0(12-13 14:45 지시로 더함): CLEAN_LAP_START(없으면 첫 사건)부터 판 끝까지 참 자세 발자국
    (FOOTPRINT)과 keepout 지도의 금지 구역 사이 틈 > 0. 금지 구역은 keepout_rects(v7, 0.0) = 공유가 아닌 구역 사각형 넷과
    keepout_extra(남쪽 주차 칸 사이 둘)를 넓히지 않은 꼴(Nav2 마스크는 이것을 로봇 중심용으로 0.06 m 넓힌 것이라 몸에는
    이 꼴을 쓴다). 집 칸 예외: 중심이 P-1 ~ E-1 선분에서 HOME_BAY_M(0.08) 안이고 주차 칸 사이 사각형에만 든 표본은 세지
    않고 keepout_home_bay_*에 적는다(12-13 판 모두 P-1에 들고 기다리고 나올 때 몸 모서리가 최대 0.0226 m 들었다). 그 구간
    참 자세 간격이 TRUTH_GAP_S를 넘으면(들어간 표본이 없을 때) 판정 못 함.
  S1 새 장면(s1b)은 물체 하나가 줄 1 · 2 · 3을 막아 b · c를 세 줄마다 본다(Obj.more_lines).
  h 유효(rs_judge와 같은 규칙): 실시간 비(참 자세 header 시각 / bag 받은 시각) ≥ 0.9, 물체 모델 자세가 기록되고 놓을 자리와
    0.01 m 안, 판 끝 까닭이 laps_end 또는 limit, run_meta.txt에 MEMSTOP 없음. 무효면 끝 코드 5와 까닭.
기록만: CLEAN_AVOID_* · CLEAN_LEG_REFUSED · CLEAN_SKIPPED 수와 문구, 바퀴 시간, 물체 · 고체 최소 틈, 긴 섬,
  몸과 금지 구역 최소 틈 · 그 자리, 돌아가는 다리 수와 다리마다 최소 틈(around_legs), 집 칸 예외로 뺀 표본과 깊이.

건너뛰기 모드(--mode skip, 또는 환경 CA_JUDGE_MODE=skip. 사용자 12-13 18:30 지시 A2, 기본 띠 0.185에서 돌아가는 다리가
  대부분 거절되는 판): a · b · e · f · g · i는 위와 같다. c는 판정에서 빼고 record.c_continue_line에 적기만 한다.
  d 대신 d_gaps_retried: 모든 장면(S3 포함)에서, 기록된 건너뛴 구간마다 CLEAN_AVOID_RETRY가 정확히 하나이고 그 구간의 첫
  GAP 뒤에 있으며, CLEAN_SKIPPED는 많아야 하나이고 있으면 그 RETRY 뒤에 있다(다시 시도한 구간이 닦이면 SKIPPED가 없다).
  또 다시 시도 줄을 실제로 보냈어야 한다: 첫 RETRY 뒤 CLEAN_SENT "line K to ..."(K는 바퀴 계획 줄 수 이상, 다시 시도 줄은
  segs 끝에 붙어 그 번호를 받는다)의 서로 다른 K가 구간 수 이상이다(구간과 K를 하나씩 맞추지는 않는다). 구간 문구를 못 읽은
  GAP · RETRY · SKIPPED가 있으면 못 지킴. 건너뛴 구간이 없으면 지킴(구간 수는 record에 적는다). S3의 옛 d(줄 끝까지 건너뛰고
  다시 시도 뒤 SKIPPED 하나)는 record.d_old에 적기만 한다.

길 검사 모드(--mode path, 사용자 12-13 18:30 지시 B3, clean_avoid_path_check 판): 건너뛰기 모드 항목에 c(돌아가 같은 줄
  잇기, S1 · S2)를 판정 항목으로 되살린다. d_gaps_retried · d_old 기록은 건너뛰기 모드와 같다. 길 검사 판의
  CLEAN_AVOID_AROUND 문구("goes around to (x, y) along the planned path (N points), skips ...")도 c에서 읽는다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
LAP = REPO / "results" / "2026-12-11" / "narrow_gap_costmap" / "scripts" / "lap"
sys.path[:0] = [str(HERE), str(LAP)]
try:
    import fleet_core  # noqa: F401 - 설치본(source한 환경)이 먼저
except ImportError:  # 시험(ROS 없이): 이 저장소의 fleet_core
    sys.path.append(str(REPO / "pc" / "fleet_core"))
import ca_scenes as cs  # noqa: E402
import gz_common as gc  # noqa: E402 - 12-11 lap 도구의 몸 · 틈 · bag 셈 그대로

RTF_MIN = 0.9
POSE_TOL = 0.01  # box_judge.POSE_TOL과 같다
TRUTH_GAP_S = 0.5  # rs_judge와 같다
LETHAL_NEAR_M = 0.10
KEEPOUT_NEAR_M = 0.30  # 중심 틈 − 몸 반경이 이 안이면 몸 다각형으로 잰다(밖이면 하한 근삿값, 기록에만 영향)
# 집 칸 예외: 중심이 P-1 ~ E-1 선분에서 이 안일 때 주차 칸 사이 사각형(keepout_extra)에만 든 것은 세지 않는다.
# 12-13 판(s1_1 · s2_1 · s3_1 ~ 3 · h4 1_on · 1_on_inv3)에서 든 표본은 모두 (0.19, 0, 0.31, 0.2) 하나, 중심 거리 최대 0.0611,
# 깊이 최대 0.0226(판 전에 잰 값, 이번 판 결과 아님)
HOME_BAY_M = 0.08
LAT_TOL_M = 0.05
COORD_TOL_M = 0.002  # 문구 좌표는 소수 셋째 자리
STAND_MAX_S = 10.0
STILL_V = 0.01
STILL_W = 0.05
SPEED_WIN_S = 0.2
VALID_ENDS = ("laps_end", "limit")
ITEMS = ("a_contact_0", "b_stop_before", "c_continue_line", "d_retry_once_then_skipped", "e_laps_end",
         "f_no_silent_stand_over_10s", "g_clean_stuck_0", "i_keepout_body_0")
MODES = ("around", "skip", "path", "edge")
SKIP_ITEMS = ("a_contact_0", "b_stop_before", "d_gaps_retried", "e_laps_end", "f_no_silent_stand_over_10s",
              "g_clean_stuck_0", "i_keepout_body_0")
PATH_ITEMS = (*SKIP_ITEMS[:2], "c_continue_line", *SKIP_ITEMS[2:])
# 가장자리 틈 고침 판(사용자 12-14, 물체 없는 e0 · H4): 물체 항목 b · c · d 대신 가장자리 다리 모두(h)와 줄 모두(j)
EDGE_ITEMS = ("a_contact_0", "e_laps_end", "f_no_silent_stand_over_10s", "g_clean_stuck_0", "h_edge_legs_all",
              "i_keepout_body_0", "j_lines_all")
V7_EDGE_LEGS = 4  # v7 계획 가장자리 다리 수(틈 0.03 ~ 0.06에서 같다)
V7_LINES = 14  # v7 계획 청소 줄 수

NUM = r"(-?[\d.]+)"
PT = rf"\({NUM}, {NUM}\)"
STOP_RE = re.compile(rf"^line (\d+): lethal ahead at {PT}, stops at {PT}")
AROUND_RE = re.compile(rf"^line (\d+): goes around to {PT}(?: along the planned path \(\d+ points\))?, skips {PT}-{PT}")
SPAN_RE = re.compile(rf"^line (\d+) {PT}-{PT}")  # GAP · RETRY · SKIPPED 머리
SENT_LINE_RE = re.compile(r"^line (\d+) to ")  # CLEAN_SENT 줄 다리
EDGE_DONE_RE = re.compile(r"^lap \d+: (\d+)/(\d+) edge legs, skipped \[(.*)\]$")  # cleaning.py CLEAN_EDGE_DONE
LAP_DONE_RE = re.compile(r"^lap \d+ in [\d.]+ s: (\d+)/(\d+) lines, \d+ deferrals, skipped \[(.*?)\], (\d+) gaps")  # CLEAN_LAP_DONE
V7_SE_CORNER = (1.98, 0.0)  # v7 지도 남동 벽 모서리(가장자리 다리 2가 원호로 도는 곳)
COVERED_RE = re.compile(r"covered ([\d.]+) of the clean grid")


def ev_line(detail, rx):
    m = rx.match(detail or "")
    return None if m is None else (int(m.group(1)), [float(v) for v in m.groups()[1:]])


def span_key(detail):
    """'line k (x0, y0)-(x1, y1)...' -> (k, x0, y0, x1, y1) 또는 None."""
    got = ev_line(detail, SPAN_RE)
    return None if got is None else (got[0], *got[1])


def same_span(a, b) -> bool:
    return a[0] == b[0] and all(abs(p - q) <= COORD_TOL_M for p, q in zip(a[1:], b[1:], strict=True))


def rear_len(fp) -> float:
    return max(-x for x, _ in fp)


def object_state(mover, obj, single):
    """(놓인 시각, 모델 자세 (x, y) 또는 None, 자세 오차 최댓값 또는 None). single이면 이름 없는 옛 기록도 이 물체로 본다."""
    def mine(r):
        return r.get("name") == obj.name or (single and r.get("name") in (None, "rs_cart", "static_box"))
    tries = [r["t"] for r in mover if r.get("ev") == "place" and mine(r)]
    oks = [r["t"] for r in mover if r.get("ev") == "place" and r.get("ok") and mine(r)]
    models = [r for r in mover if r.get("ev") == "model" and mine(r) and tries and r["t"] >= tries[0]]
    # 놓인 시각: 첫 모델 기록 직전(같은 시각 포함)의 놓기 요청. 상자는 요청 전에 생길 수 없고, 답을 기다리는 동안(최대 5 s)
    # mover는 모델 기록을 남기지 못한다(그동안 노드 시계도 요청 때 값에 머문다). create 답이 늦어 ok false로 적혀도 상자는
    # 생길 수 있고(12-13 s1b_1: 9.752 요청, 9.756에 생김, ok는 62.75의 다시 놓기), 정말 실패한 첫 시도 뒤 다시 놓아 생긴
    # 상자는 그 다시 놓기부터 있다. 모델 기록이 없으면 첫 ok 놓기, 둘 다 없으면 놓이지 않음
    if models:
        placed = max(t for t in tries if t <= models[0]["t"])
    else:
        placed = oks[0] if oks else None
    err = max((math.hypot(r["x"] - obj.xy[0], r["y"] - obj.xy[1]) for r in models), default=None)
    return placed, ((models[0]["x"], models[0]["y"]) if models else None), err


def max_gap(times, t0, t1):
    ts = sorted(t for t in times if t0 <= t <= t1)
    if not ts:
        return math.inf
    edges = [t0, *ts, t1]
    return max(b - a for a, b in zip(edges, edges[1:]))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def stands(seq, t0, t1, ev_times):
    """[t0, t1] 안에서 선 구간마다 사건 없이 가장 길게 선 초. [(선 시작, 끝, 사건 없는 가장 긴 초, 자리)]."""
    seq = [s for s in seq if t0 <= s[0] <= t1]
    out, start, j = [], None, 0

    def close(s, e, where):
        cuts = [s, *sorted(t for t in ev_times if s < t < e), e]
        out.append((s, e, max(b - a for a, b in zip(cuts, cuts[1:])), where))

    for i, (t, x, y, yaw) in enumerate(seq):
        while j < i and t - seq[j + 1][0] >= SPEED_WIN_S:
            j += 1
        if j == i or t - seq[j][0] <= 0:
            continue
        dt = t - seq[j][0]
        still = (math.hypot(x - seq[j][1], y - seq[j][2]) / dt < STILL_V
                 and abs(wrap(yaw - seq[j][3])) / dt < STILL_W)
        if still and start is None:
            start = (seq[j][0], (round(x, 3), round(y, 3)))
        elif not still and start is not None:
            close(start[0], seq[i - 1][0], start[1])
            start = None
    if start is not None:
        close(start[0], seq[-1][0], start[1])
    return out


def edge_facts(mine, seq, solid_gap) -> dict:
    """가장자리 바퀴 사실(사용자 12-14 가장자리 틈 고침 판, H4 판정기도 쓴다). mine: 청소 로봇 사건 [(t, code, source, detail)].
    edge_done: 첫 CLEAN_EDGE_DONE 글의 [끝낸 수, 전체, 건너뛴 목록 글], lines_done: 첫 CLEAN_LAP_DONE 글의 [끝낸 줄, 전체,
    건너뛴 목록 글, 빈틈 수](글이 없거나 꼴이 다르면 None). clean_skipped: CLEAN_SKIPPED 수.
    edge_window: 첫 가장자리 CLEAN_SENT("edge ")부터 첫 CLEAN_EDGE_DONE까지. 그 동안 몸과 벽 · 진열대 최소 틈과 그 자리,
    남동 벽 모서리와 로봇 중심 최소 거리(기록만: 원호 0.12를 따르면 꺾인 점을 지날 때보다 약 0.05 m 멀다)."""
    def first(code, rx):
        d = next((d for _, c, _, d in mine if c == code), None)
        m = rx.match(d or "")
        if m is None:
            return None
        return [int(m.group(1)), int(m.group(2)), m.group(3).strip(), *(int(g) for g in m.groups()[3:])]
    lap = next((d for _, c, _, d in mine if c == "CLEAN_LAP_DONE"), None)
    cov = COVERED_RE.search(lap or "")
    out = {"edge_done": first("CLEAN_EDGE_DONE", EDGE_DONE_RE), "lines_done": first("CLEAN_LAP_DONE", LAP_DONE_RE),
           "covered": None if cov is None else float(cov.group(1)),
           "clean_skipped": sum(1 for _, c, _, _ in mine if c == "CLEAN_SKIPPED"),
           "edge_window": None, "edge_solid_min_gap": None, "edge_min_at": None, "se_corner_min_dist": None}
    t0 = next((t for t, c, _, d in mine if c == "CLEAN_SENT" and (d or "").startswith("edge ")), None)
    t1 = next((t for t, c, _, _ in mine if c == "CLEAN_EDGE_DONE"), None)
    if t0 is not None and t1 is not None and t1 > t0:
        out["edge_window"] = [round(t0, 2), round(t1, 2)]
        out["se_corner_min_dist"] = min((math.dist((x, y), V7_SE_CORNER) for t, x, y, _ in seq if t0 <= t <= t1),
                                        default=None)
        if solid_gap is not None:
            inside = [(solid_gap(x, y, yaw), t, x, y) for t, x, y, yaw in seq if t0 <= t <= t1]
            if inside:
                g, t, x, y = min(inside)
                out["edge_solid_min_gap"], out["edge_min_at"] = g, [round(t, 2), round(x, 4), round(y, 4)]
    return out


def edge_items(f) -> dict:
    """h: 가장자리 다리를 모두 끝내고 건너뛴 다리 없음(v7 4개). j: v7 줄 14개를 모두 끝내고(다시 시도 줄이 더해지지 않음)
    건너뛴 줄 · 남은 빈틈 · CLEAN_SKIPPED가 없다."""
    e, ln = f.get("edge_done"), f.get("lines_done")
    return {"h_edge_legs_all": e is not None and e[0] == e[1] == V7_EDGE_LEGS and e[2] == "",
            "j_lines_all": (ln is not None and ln[0] == ln[1] == V7_LINES and ln[2] == "" and ln[3] == 0
                            and f.get("clean_skipped") == 0)}


def plan_waits(mine) -> list:
    """길 검사(clean_avoid_path_check) 기록: CLEAN_AVOID_PLAN(물음)마다 같은 줄의 다음 CLEAN_AVOID_AROUND(보냄) ·
    CLEAN_AVOID_GAP(건너뜀)까지 걸린 시간 [물은 시각, 줄, 판단까지 s, 판단 사건]. 판단이 없으면 None.
    관제는 답을 받은 다음 걸음에 판단하므로 planner 답까지 시간의 위쪽 값이다."""
    out = []
    for i, (t, c, _, d) in enumerate(mine):
        if c != "CLEAN_AVOID_PLAN":
            continue
        m = re.match(r"^line (\d+): ", d)
        k = int(m.group(1)) if m else None
        nxt = next(((t2, c2) for t2, c2, _, d2 in mine[i + 1:]
                    if c2 in ("CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP")
                    and re.match(rf"^line {k}\b", d2)), None) if k is not None else None
        out.append([round(t, 2), k, None if nxt is None else round(nxt[0] - t, 2),
                    None if nxt is None else nxt[1]])
    return out


def facts_of(scene, truth, events, pairs, mover, end_why=None, memstop=False, lines=None, solid_gap=None, fp=None,
             keepout=None):
    """truth: [(t, x, y, yaw)] 청소 로봇, events: [(t, code, source, detail)], pairs: [(받은 시각, 시뮬 시각)],
    mover: ca_mover.jsonl 줄들, lines: 청소 줄 [(a, b)], solid_gap(x, y, yaw) -> 벽 · 진열대 몸 틈(겹치면 0),
    keepout: keepout_gaps_fn() 꼴(없으면 i 판정 못 함)."""
    fp = fp or gc.footprint()
    sc = cs.SCENES[scene]
    seq = sorted(truth)
    mine = [e for e in events if e[2] == cs.CLEANER]
    f = {"scene": scene, "rtf": gc.rtf(pairs), "end_why": end_why, "memstop": memstop, "n_truth": len(seq)}

    def first(code):
        return next((t for t, c, _, _ in mine if c == code), None)

    f["lap_start"], f["laps_end"] = first("CLEAN_LAP_START"), first("CLEAN_LAPS_END")
    f["lap_done"] = first("CLEAN_LAP_DONE")
    f["lap_time"] = None if f["lap_start"] is None or f["lap_done"] is None else round(f["lap_done"] - f["lap_start"], 1)
    f["clean_stuck"] = sum(1 for e in mine if e[1] == "CLEAN_STUCK")
    f["counts"] = {c: sum(1 for e in mine if e[1] == c) for c in
                   ("CLEAN_AVOID_STOP", "CLEAN_AVOID_PLAN", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP",
                    "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED", "CLEAN_LEG_REFUSED", "BLOCKED_WAIT", "CLEAN_LINE_DONE")}
    f["plan_waits"] = plan_waits(mine)
    f.update(edge_facts(mine, seq, solid_gap))
    f["avoid_events"] = [[round(t, 2), c, d] for t, c, _, d in mine
                         if c.startswith("CLEAN_AVOID_") or c in ("CLEAN_SKIPPED", "CLEAN_LEG_REFUSED")]
    # 판 끝: 마지막 참 자세 · 사건 · mover 끝 기록 가운데 늦은 것(참 자세가 판 끝 전에 끊기면 a · i 판정 못 함)
    mover_end = [r["t"] for r in mover if r.get("ev") == "end" and isinstance(r.get("t"), (int, float))]
    t_end = max([s[0] for s in seq[-1:]] + [e[0] for e in events[-1:]] + mover_end[-1:], default=None)
    single = len(sc.objects) == 1
    track = gc.Track(seq)
    objs = []
    for o in sc.objects:
        placed, pose, err = object_state(mover, o, single)
        row = {"name": o.name, "line": o.line, "xy": list(o.xy), "placed": placed, "model_xy": pose, "model_err": err,
               "min_gap": None, "inside": False, "first_contact": None, "stop": None, "around": None,
               "line_end": None if lines is None else list(lines[o.line][1]), "more": {}}
        if placed is not None and pose is not None:
            rect = gc.box_rect(pose, o.half, o.half_y)
            least = math.inf
            for t, x, y, yaw in seq:
                if t < placed:
                    continue
                g, ins = gc.box_gap(rect, x, y, yaw, fp)
                least = min(least, g)
                row["inside"] = row["inside"] or ins
                if (g <= 0 or ins) and row["first_contact"] is None:
                    row["first_contact"] = t
            row["min_gap"] = None if least == math.inf else least

            def line_facts(line):
                stop, around = None, None
                # b: 놓인 뒤 그 줄 STOP 가운데 lethal 점이 이 물체 가까이인 첫 것
                for t, c, _, d in mine:
                    got = ev_line(d, STOP_RE) if c == "CLEAN_AVOID_STOP" else None
                    if got is None or got[0] != line or t < placed:
                        continue
                    lx, ly = got[1][0], got[1][1]
                    if cs.rect_point_gap(rect, (lx, ly)) > LETHAL_NEAR_M:
                        continue
                    q = track.at(t, TRUTH_GAP_S)
                    gap = None if q is None else gc.box_gap(rect, q[1], q[2], q[3], fp)
                    stop = {"t": t, "lethal": [lx, ly], "stops_at": got[1][2:4],
                            "gap": None if gap is None else round(gap[0], 4),
                            "inside": None if gap is None else gap[1]}
                    break
                # c: 그 줄 AROUND 뒤 같은 줄 다시 보냄 · 줄 끝남 · 너머 지남
                # 멈춤 → 돌아가기: 그 줄의 STOP 뒤(같은 시각 포함) AROUND만 센다
                t_a = None if stop is None else next(
                    (t for t, c, _, d in mine if c == "CLEAN_AVOID_AROUND" and t >= stop["t"]
                     and (ev_line(d, AROUND_RE) or (None,))[0] == line), None)
                if t_a is not None:
                    t_s = next((t for t, c, _, d in mine if c == "CLEAN_SENT" and t > t_a
                                and (d or "").startswith(f"line {line} ")), None)
                    t_d = None if t_s is None else next(
                        (t for t, c, _, d in mine if c == "CLEAN_LINE_DONE" and t > t_s
                         and (d or "").startswith(f"line {line} (")), None)
                    passed = None
                    # 다시 보낸 줄 다리(CLEAN_SENT ~ CLEAN_LINE_DONE) 동안만 본다. 돌아가는 다리는 복귀점(너머 면 + 약
                    # 0.12 m)에서 끝나므로 그 다리 중에 지난 것은 줄을 이은 것으로 세지 않는다
                    if lines is not None and t_s is not None and t_d is not None:
                        a, b = lines[line]
                        L = math.dist(a, b)
                        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
                        corners = [(rect[0], rect[1]), (rect[0], rect[3]), (rect[2], rect[1]), (rect[2], rect[3])]
                        far = max((px - a[0]) * ux + (py - a[1]) * uy for px, py in corners)
                        passed = False
                        for t, x, y, _ in track.between(t_s, t_d):
                            along = (x - a[0]) * ux + (y - a[1]) * uy
                            lat = -(x - a[0]) * uy + (y - a[1]) * ux
                            if along >= far + rear_len(fp) and abs(lat) <= LAT_TOL_M:
                                passed = True
                                break
                    around = {"t": t_a, "sent_again": t_s, "line_done": t_d, "passed_beyond": passed}
                return stop, around
            row["stop"], row["around"] = line_facts(o.line)
            row["more"] = {str(k): dict(zip(("stop", "around"), line_facts(k))) for k in o.more_lines}
        objs.append(row)
    f["objects"] = objs
    # a의 참 자세 끊김: 물체를 놓은 때(없으면 CLEAN_LAP_START, 그것도 없으면 첫 사건)부터 판 끝까지, 첫 표본 앞 틈도 센다
    placed_ts = [o["placed"] for o in objs if o["placed"] is not None]
    t_from = min(placed_ts) if placed_ts else f["lap_start"] if f["lap_start"] is not None else \
        (events[0][0] if events else None)
    f["truth_window"] = [t_from, t_end]
    f["truth_max_gap"] = (None if not seq or t_from is None or t_end is None
                          else max_gap([s[0] for s in seq], t_from, t_end))
    # d: 건너뛴 구간
    gaps, retries, skips = [], [], []  # gaps: (첫 GAP 시각, 구간)
    for t, c, _, d in mine:
        k = span_key(d) if c in ("CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED") else None
        if c == "CLEAN_AVOID_GAP" and k is not None and not any(same_span(k, g) for _, g in gaps):
            gaps.append((t, k))
        elif c == "CLEAN_AVOID_RETRY" and k is not None:
            retries.append((t, k))
        elif c == "CLEAN_SKIPPED" and k is not None:
            skips.append((t, k))
    spans = []
    for t_gap, g in gaps:
        rts = [t for t, k in retries if same_span(k, g)]
        sks = [t for t, k in skips if same_span(k, g)]
        spans.append({"span": list(g), "gap_t": round(t_gap, 2), "retries": len(rts),
                      "retries_before_gap": sum(1 for t in rts if t <= t_gap), "skipped": len(sks),
                      "skipped_after_retry": sum(1 for t in sks if len(rts) == 1 and t > rts[0])})
    f["spans"] = spans
    # 다시 시도 줄을 보낸 일: 첫 RETRY 뒤 CLEAN_SENT "line K to"의 K(바퀴 계획 줄 수 이상)
    t_retry = min((t for t, _ in retries), default=None)
    f["retry_sends"] = None if lines is None else sorted({
        int(mt.group(1)) for t, c, _, d in mine
        if c == "CLEAN_SENT" and t_retry is not None and t >= t_retry
        for mt in [SENT_LINE_RE.match(d or "")] if mt and int(mt.group(1)) >= len(lines)})
    f["unparsed_span_events"] = sum(1 for _, c, _, d in mine if c in ("CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY",
                                                                      "CLEAN_SKIPPED") and span_key(d) is None)
    # a: 벽 · 진열대
    f["solid_min_gap"] = None
    if solid_gap is not None and seq:
        f["solid_min_gap"] = min(solid_gap(x, y, yaw) for _, x, y, yaw in seq)
    # i: 몸과 금지 구역(바퀴 시작, 없으면 첫 사건부터 판 끝까지)
    k_from = f["lap_start"] if f["lap_start"] is not None else (events[0][0] if events else None)
    f.update(keepout_facts(seq, mine, keepout, k_from, t_end) if keepout is not None and k_from is not None
             else {"keepout_min_gap": None, "keepout_inside_samples": 0, "keepout_truth_max_gap": None,
                   "around_legs": []})
    # f: 사건 없이 선 일
    f["stands_over"] = []
    if f["lap_start"] is not None and f["laps_end"] is not None:
        ev_t = [t for t, _, _, _ in mine]
        f["stands_over"] = [{"from": round(s, 2), "to": round(e, 2), "silent_s": round(q, 1), "at": w}
                            for s, e, q, w in stands(seq, f["lap_start"], f["laps_end"], ev_t) if q > STAND_MAX_S]
    return f


def keepout_gaps_fn():
    """-> gaps(x, y, yaw): 금지 구역 사각형마다 몸 발자국과의 최소 틈(겹치면 0). gaps.rects, gaps.extra(keepout_extra 번호).
    금지 구역은 fleet map의 keepout_rects(v7, 0.0): 공유가 아닌 구역 사각형(OUT_DOCK · EXPRESS · J_E · WORK_DOCK)과
    keepout_extra(남쪽 주차 칸 사이 둘)를 넓히지 않은 것. Nav2 keepout 지도(arena_v7_keepout.pgm)의 막힌 칸은 이것을 로봇
    중심용으로 0.06 m 넓힌 것(keepout_extra는 그대로)이라, 몸으로 견주면 평소 줄(줄 4는 OUT_DOCK과 몸 틈 0.0465)에서도 걸린다."""
    from fleet_core.fleet_map import load_fleet_map
    from fleet_core.fleet_map.keepout import keepout_rects
    site = load_fleet_map("v7")
    rects = [tuple(r) for r in keepout_rects(site, 0.0)]
    extra_set = {tuple(r) for r in getattr(site, "keepout_extra", ())}
    polys = [[(a, b), (c, b), (c, d), (a, d)] for a, b, c, d in rects]
    fp = gc.footprint()
    reach = max(math.hypot(x, y) for x, y in fp)

    def gaps(x, y, yaw):
        out, poly = [], None
        for (a, b, c, d), rp in zip(rects, polys):
            centre = math.hypot(max(a - x, 0.0, x - c), max(b - y, 0.0, y - d))
            if centre - reach > KEEPOUT_NEAR_M:
                out.append(centre - reach)  # 멀면 근삿값(실제보다 작다)
                continue
            poly = poly or gc.body_poly(x, y, yaw, fp)
            out.append(gc.poly_gap(poly, rp))
        return out
    # Nav2 keepout 지도: 시뮬이 Nav2에 주는 그 PGM(0.01 m 칸, 막힌 칸 0)을 그대로 읽는다(기록용)
    mask_closed = keepout_mask_fn()
    gaps.mask_closed = mask_closed
    gaps.rects = rects
    gaps.extra = frozenset(i for i, r in enumerate(rects) if r in extra_set)
    gaps.home = tuple((site.nodes[n].x, site.nodes[n].y) for n in ("P-1", "E-1"))
    return gaps


KEEPOUT_MAP = REPO / "sim" / "fleet_gz_sim" / "maps" / "arena_v7_keepout"


def keepout_mask_fn(stem=KEEPOUT_MAP):
    """-> closed(x, y): 로봇 중심이 Nav2 keepout 지도(<stem>.pgm · .yaml, 0 = 막힌 칸)의 막힌 칸인가. 지도 밖은 False."""
    import yaml
    meta = yaml.safe_load(stem.with_suffix(".yaml").read_text(encoding="utf-8"))
    data = stem.with_suffix(".pgm").read_bytes()
    from fleet_core.fleet_map.keepout import pgm_size
    width, height = pgm_size(data)
    pixels = data[len(data) - width * height:]
    res, (ox, oy) = float(meta["resolution"]), meta["origin"][:2]

    def closed(x, y):
        i, j = math.floor((x - ox) / res), math.floor((y - oy) / res)
        if not (0 <= i < width and 0 <= j < height):
            return False
        return pixels[(height - 1 - j) * width + i] == 0  # PGM은 위 줄(큰 y)부터
    return closed


def overlap_depth(poly, rect) -> float:
    """겹친 깊이(기록용 근삿값): 사각형 안에 든 몸 꼭짓점의 사각형 변까지 거리와, 몸 안에 든 사각형 모서리의 몸 변까지
    거리 가운데 큰 것."""
    x0, y0, x1, y1 = rect
    d = 0.0
    for px, py in poly:
        if x0 < px < x1 and y0 < py < y1:
            d = max(d, min(px - x0, x1 - px, py - y0, y1 - py))
    edges = list(zip(poly, poly[1:] + poly[:1]))
    for c in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        if gc.in_poly(poly, c):
            d = max(d, min(gc.seg_point_gap(c, p, q) for p, q in edges))
    return d


def keepout_facts(seq, mine, gaps, t_from=None, t_end=None) -> dict:
    """i 항목 사실. seq 참 자세 [(t, x, y, yaw)], mine 청소 로봇 사건 [(t, code, source, detail)], gaps: keepout_gaps_fn().
    t_from(없으면 처음)부터 센다. 중심이 집 칸 길(gaps.home = P-1 ~ E-1 선분)에서 HOME_BAY_M 안이고 keepout_extra(주차 칸
    사이)에만 든 표본은 세지 않고 keepout_home_bay_*에 적는다(12-13 판 모두 P-1에 들고 기다리고 나올 때 몸 모서리가
    최대 0.0226 m 들었다, clean_avoid와 관계없는 이전 동작). 돌아가는 다리(CLEAN_AVOID_AROUND부터 그 뒤 첫 CLEAN_SENT ·
    CLEAN_DETOUR_FAILED · CLEAN_AVOID_AROUND 앞까지, 다리 자신의 CLEAN_SENT "detour ..."는 건너뜀)마다 최소 틈을 적는다.
    keepout_mask_centre_samples: 로봇 중심이 Nav2 keepout 지도(0.06 넓힌 꼴)의 막힌 곳에 든 표본 수(기록만)."""
    ev = sorted((t, c, d or "") for t, c, _, d in mine)
    home = getattr(gaps, "home", None)
    out = {"keepout_min_gap": None, "keepout_min_at": None, "keepout_inside_samples": 0, "keepout_first_inside": None,
           "keepout_max_depth": 0.0, "keepout_home_bay_samples": 0, "keepout_home_bay_max_depth": 0.0,
           "keepout_min_gap_off_home": None, "keepout_min_off_home_at": None, "keepout_mask_centre_samples": 0,
           "keepout_truth_max_gap": None, "around_legs": []}
    pts = []
    for t, x, y, w in seq:
        if t_from is not None and t < t_from:
            continue
        g = gaps(x, y, w)
        m = min(g)
        pts.append((t, m))
        if hasattr(gaps, "mask_closed") and gaps.mask_closed(x, y):
            out["keepout_mask_centre_samples"] += 1
        if out["keepout_min_gap"] is None or m < out["keepout_min_gap"]:
            out["keepout_min_gap"], out["keepout_min_at"] = m, [round(t, 2), round(x, 3), round(y, 3)]
        # 집 칸 예외 자리에서는 주차 칸 사이 사각형을 빼고 견준 최소 틈(기록)
        at_home = home is not None and gc.seg_point_gap((x, y), home[0], home[1]) <= HOME_BAY_M
        off = min([v for i, v in enumerate(g) if not (at_home and i in gaps.extra)], default=None)
        if off is not None and (out["keepout_min_gap_off_home"] is None or off < out["keepout_min_gap_off_home"]):
            out["keepout_min_gap_off_home"], out["keepout_min_off_home_at"] = off, [round(t, 2), round(x, 3), round(y, 3)]
        hit = [i for i, v in enumerate(g) if v <= 0]
        if not hit:
            continue
        poly = gc.body_poly(x, y, w)
        depth = max(overlap_depth(poly, gaps.rects[i]) for i in hit)
        if at_home and all(i in gaps.extra for i in hit):
            out["keepout_home_bay_samples"] += 1
            out["keepout_home_bay_max_depth"] = max(out["keepout_home_bay_max_depth"], depth)
        else:
            out["keepout_inside_samples"] += 1
            out["keepout_max_depth"] = max(out["keepout_max_depth"], depth)
            if out["keepout_first_inside"] is None:
                out["keepout_first_inside"] = [round(t, 2), round(x, 3), round(y, 3),
                                               [list(gaps.rects[i]) for i in hit]]
    if seq and t_from is not None and t_end is not None:
        out["keepout_truth_max_gap"] = max_gap([s[0] for s in seq], t_from, t_end)
    for i, (ta, c, _) in enumerate(ev):
        if c != "CLEAN_AVOID_AROUND":
            continue
        # 관제는 AROUND와 같은 걸음에 다리 자신의 CLEAN_SENT "detour k ..."를 낸다: 그 다음 보낸 다리까지
        tb = next((t for t, c2, d2 in ev[i + 1:]
                   if (c2 == "CLEAN_SENT" and not d2.startswith("detour "))
                   or c2 in ("CLEAN_DETOUR_FAILED", "CLEAN_AVOID_AROUND")), None)
        leg = [m for t, m in pts if t >= ta and (tb is None or t < tb)]
        out["around_legs"].append({"from": round(ta, 2), "to": None if tb is None else round(tb, 2),
                                   "min_gap": min(leg) if leg else None, "samples": len(leg)})
    return out


def invalid(f) -> list[str]:
    why = []
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < RTF_MIN:
        why.append(f"real-time factor {round(f['rtf'], 4)} < {RTF_MIN}")
    if f["end_why"] not in VALID_ENDS:
        why.append(f"run did not end by the mover (end {f['end_why']})")
    if f["memstop"]:
        why.append("MEMSTOP")
    for o in f["objects"]:
        if o["model_xy"] is None or o["model_err"] is None or o["model_err"] > POSE_TOL:
            why.append(f"{o['name']} pose not recorded or off by {o['model_err']} m")
    return why


def _all(vals):
    vals = list(vals)
    if any(v is False for v in vals):
        return False
    return None if not vals or any(v is None for v in vals) else True


def judge(f, mode: str = "around") -> dict:
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
    why = invalid(f)
    if why:
        return {"verdict": "invalid", "mode": mode, "items": {}, "why": why}
    sc = cs.SCENES[f["scene"]]
    it = {}
    # a
    obj_bad = any(o["min_gap"] is not None and (o["min_gap"] <= 0 or o["inside"]) for o in f["objects"])
    solid_bad = f["solid_min_gap"] is not None and f["solid_min_gap"] <= 0
    unknown = (f["solid_min_gap"] is None or any(o["min_gap"] is None for o in f["objects"])
               or f["truth_max_gap"] is None or f["truth_max_gap"] > TRUTH_GAP_S)
    it["a_contact_0"] = False if obj_bad or solid_bad else None if unknown else True

    def judged(o):  # 물체의 판정 줄마다 (첫 접촉, 그 줄 사실)
        yield o["first_contact"], o
        for x in (o.get("more") or {}).values():
            yield o["first_contact"], x

    if mode == "edge":  # 물체 항목(b · c · d) 없이 a · e · f · g · i와 가장자리 h · j
        return _common_items(f, it, mode, {**edge_items(f)}, EDGE_ITEMS)

    # b
    def stop_ok(first_contact, o):
        s = o["stop"]
        if s is None:
            return False
        if first_contact is not None and s["t"] >= first_contact:
            return False
        return None if s["gap"] is None else (s["gap"] > 0 and not s["inside"])
    it["b_stop_before"] = _all(stop_ok(fc, x) for o in f["objects"] for fc, x in judged(o))

    # c · d
    def around_ok(o):
        a = o["around"]
        if a is None or a["sent_again"] is None or a["line_done"] is None:
            return False
        return a["passed_beyond"]
    if sc.around:
        it["c_continue_line"] = _all(around_ok(x) for o in f["objects"] for _, x in judged(o))
        it["d_retry_once_then_skipped"] = "n/a"
    else:
        it["c_continue_line"] = "n/a"
        # 물체 줄에서 남은 부분을 줄 끝까지 건너뛴 구간이 있어야 한다(구간 끝이 줄 끝, 0.002 m 안)
        def to_end(o):
            end = o.get("line_end")
            if end is None:
                return None
            return any(s["span"][0] == o["line"] and math.dist(s["span"][3:5], end) <= COORD_TOL_M
                       for s in f["spans"])
        on_line = _all(to_end(o) for o in f["objects"])
        pairs_ok = (bool(f["spans"]) and f["unparsed_span_events"] == 0
                    and all(s["retries"] == 1 and s["retries_before_gap"] == 0
                            and s["skipped"] == 1 and s["skipped_after_retry"] == 1 for s in f["spans"]))
        it["d_retry_once_then_skipped"] = False if not pairs_ok or on_line is False else on_line
    record = {}
    if mode in ("skip", "path"):
        # skip은 c를 기록만, path는 c를 판정(B3). 건너뛴 구간은 모든 장면에서 d_gaps_retried(사용자 A2 문구), S3의 옛 d는 기록만
        if mode == "skip":
            record["c_continue_line"] = it.pop("c_continue_line")
        record["d_old"] = it.pop("d_retry_once_then_skipped")
        record["spans"] = len(f["spans"])
        record["retry_sends"] = f.get("retry_sends")
        sends = f.get("retry_sends")
        it["d_gaps_retried"] = (f["unparsed_span_events"] == 0
                                and all(s["retries"] == 1 and s["retries_before_gap"] == 0
                                        and s["skipped"] <= 1 and s["skipped_after_retry"] == s["skipped"]
                                        for s in f["spans"])
                                and (not f["spans"] or (sends is not None and len(sends) >= len(f["spans"]))))
    return _common_items(f, it, mode, {}, None, record)


def _common_items(f, it, mode, extra, order, record=None) -> dict:
    """e · f · g · i를 더하고(extra 항목도) 판정한다. order가 있으면 항목을 그 순서로."""
    it["e_laps_end"] = f["laps_end"] is not None
    it["f_no_silent_stand_over_10s"] = None if f["laps_end"] is None or f["lap_start"] is None else not f["stands_over"]
    it["g_clean_stuck_0"] = f["clean_stuck"] == 0
    tg = f.get("keepout_truth_max_gap")
    it["i_keepout_body_0"] = (False if f.get("keepout_inside_samples") else
                              None if f.get("keepout_min_gap") is None or tg is None or tg > TRUTH_GAP_S else True)
    it.update(extra)
    if order is not None:
        it = {k: it[k] for k in order}
    v = _all(x for x in it.values() if x != "n/a")
    verdict = {True: "pass", False: "fail", None: "undetermined"}[v]
    why = [k for k, x in it.items() if x is None]
    out = {"verdict": verdict, "mode": mode, "items": it, "why": [f"{k} not judged" for k in why]}
    if record:
        out["record"] = record
    return out


def exit_code(verdict: str) -> int:
    return {"pass": 0, "fail": 4}.get(verdict, 5)


def load(run_dir: Path, scene: str) -> dict:
    truth, events, pairs = gc.load_bag(run_dir, [cs.CLEANER], cs.CLEANER)
    mover = gc.read_jsonl(run_dir / "ca_mover.jsonl") or gc.read_jsonl(run_dir / "board_mover.jsonl")
    ends = [r.get("why") for r in mover if r.get("ev") == "end"]
    meta = run_dir / "run_meta.txt"
    memstop = meta.exists() and "MEMSTOP" in meta.read_text(encoding="utf-8", errors="replace")
    return facts_of(scene, truth[cs.CLEANER], events, pairs, mover, end_why=ends[-1] if ends else None,
                    memstop=memstop, lines=[(a, b) for a, b, *_ in gc.clean_plan().lines],
                    solid_gap=gc.solid_gap_fn(), keepout=keepout_gaps_fn())


def _clean(v):
    if isinstance(v, float):
        return None if not math.isfinite(v) else round(v, 4)
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    return v


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--scene", choices=sorted(cs.SCENES))
    ap.add_argument("--json", type=Path)
    ap.add_argument("--mode", choices=MODES, default=os.environ.get("CA_JUDGE_MODE") or "around",
                    help="skip: 건너뛰기 모드(c 기록만, d_gaps_retried). 기본은 환경 CA_JUDGE_MODE, 없으면 around")
    a = ap.parse_args(argv)
    out = {"run": a.run.name, "mode": a.mode}
    try:
        scene = a.scene or cs.parse_run(a.run.resolve().name)[0]
        out["scene"] = scene
        if not (a.run / "bag").exists():
            raise FileNotFoundError(f"no bag in {a.run}")
        f = load(a.run, scene)
        out.update(judge(f, a.mode))
        out["facts"] = f
    except KeyError as exc:
        out.update(verdict="tool_error", why=[f"cannot tell the scene from the folder name {exc} (use --scene)"])
    except Exception as exc:  # 도구 오류는 끝 코드 5로
        out.update(verdict="tool_error", why=[repr(exc)])
    out = _clean(out)
    text = json.dumps(out, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    return exit_code(out["verdict"])


if __name__ == "__main__":
    sys.exit(main())
