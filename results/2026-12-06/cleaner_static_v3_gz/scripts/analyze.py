#!/usr/bin/env python3
"""TT-75 v2 Gazebo 재판 판정(기준 docs/cleaner_static_v2_gz_rerun_criteria_2026-12-05.md, 그 바탕인
docs/cleaner_static_v2_gz_criteria_2026-12-05.md 1.2 · 2 · 3절). 12-05 판정 도구에서 바꾼 것은 재판 기준 1 · 2절:
V8b 끼임을 원기둥 몸 틈 0.02 m 안 정지로, edge 1 끝점 예외는 edge 1을 보낸 뒤만, 12-05 정의 끼임(적기만)의
창 시작은 0.01 s 격자, 놓기 응답이 모두 ok: false면 첫 모델 기록 시각을 놓인 시각으로, 물체 최소 틈 mm.

    python3 analyze.py <판 폴더>... [--json out.jsonl]   # 판마다 한 줄 JSON(사실, 판정)
                                                       # 불합격 · 판정 못 함 · 버림: 끝 코드 4
    python3 analyze.py --check <판 폴더>                 # 버릴 판이면 까닭을 찍고 끝 코드 3

12-04 results/2026-12-04/cleaner_static/scripts/analyze.py에 v2 기록(기준 2절 표)과 V 판 판정을 더했다.
판 폴더 이름은 <묶음>_<번호>(scenes.GROUPS, 예: v1_2). bag(mcap), board_mover.jsonl을 읽는다.
몸 틈 셈은 FollowWall 브랜치 results/2026-12-01/cleaner_fix_gz/analyze.py의 body_pts · rect_gap ·
corner_inside와 같다(원기둥은 중심 거리 − 반지름). 시각은 모두 시뮬 시각이다.
v2 사건 문구는 pc/fleet_core/fleet_core/traffic/zone/cleaning.py의 f-string에서 왔다. 시험
(test_analyze.py)이 그 f-string을 그대로 그려 아래 정규식에 넣어 보므로, 문구가 바뀌면 시험이 깨진다.

12-06(TT-75 v3, results/2026-12-05/cleaner_static_v2_gz_rerun/scripts에서 옮겨 고침):
- 치우기 응답이 모두 ok: false여도 모델 기록이 끊기면 마지막 모델 기록 시각을 치운 시각으로 본다(removed_by_model).
- "어떤 사건 뒤"를 모두 기록 차례로 가린다: 첫 바퀴 경계(첫 CLEAN_LAP_DONE), V7 retry failed가 다시 보낸 뒤인가,
  V7 미룬 뒤 후진 · edge 1 다시 보냄은 첫 바퀴 안만(12-05 재판 README 2절 끝 남은 지적 셋).
- 관제 v3 동작을 읽는다: 미룬 줄을 몸 틈 안이라 보내지 않고 남긴 것(BODY_SKIP, 남긴 부분으로 셈),
  물러나기 한도에 닿아 가장자리 다리를 포기한 것(CLEAN_EDGE_BACK_GIVEN_UP, V7의 포기 길 판정).
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes  # noqa: E402

CONTACT_M = 0.005  # 접촉: 몸 틈이 이것 밑(11.2 기준 5와 같음)
GAP_MIN = 0.010  # 물체 최소 틈 합격선
RTF_MIN = 0.9
POSE_TOL = 0.01  # 기록된 물체 자세와 놓을 점의 차 상한
STOP_V = 0.01  # 참 속도가 이것 밑이면 섰다
STOP_S = 1.0
STUCK_ODOM_V = 0.03  # 12-05 정의 끼임(적기만, 12-03 G8b 정의): 섰는데 odom은 이 속도 이상
WEDGE_GAP_M = 0.02  # 재판 기준 1절 끼임: 원기둥 몸 틈이 이것 이하인 정지
GRID_S = 0.01  # 재판 기준 2절 2번: 12-05 정의 끼임의 창 시작 격자
NO_PROGRESS_WITHIN = 5.0
ARRIVE_M = 0.05  # edge 1 끝점에 닿았다고 보는 거리(Nav2 xy_goal_tolerance)
LOOK_M = 0.30  # V7 상자 앞에서 섬: 그 정지 구간의 상자 몸 틈 최솟값 상한(감지 앞 거리)
# board_mover는 물체가 있는 동안 Gazebo 모델 자세를 이 간격(Gazebo 시각)마다 적는다(removed_by_model)
MODEL_PERIOD_S = 1.0
MODEL_GAP_S = 3.0  # 모델 기록 끊김을 치움으로 보려면 끊김이 판 끝까지 이만큼 넘게 이어져야 한다(기록 셋 빠짐)
LINES = 14  # 첫 바퀴 줄 수. 이 번호 이상은 다시 시도 줄(기준 2절)
EDGES = 4
ROBOTS = ("pode1", "pode2", "pode3")
CLEANER = "pode3"
WHAT = re.compile(r"^(line|edge) (\d+)\b")
AT = re.compile(r"at \(([-\d.]+), ([-\d.]+)\)")
# v2 사건 문구(cleaning.py _clean_skip_rest · _edge_skip_rest · _clean_retry_rests · _lost_note ·
# _clean_lap_report). 시험 test_v2_patterns_match_the_f_strings_in_cleaning_py가 지킨다
SKIP_REST = re.compile(r"^line (\d+): .*, skips the rest \([\d.]+-[\d.]+ m of the line, .*\), "
                       r"(\d+) cells left, retries once at the end of the lap$")
RETRY_FAILED_LINE = re.compile(r"^line (\d+) \(retry of ((?:line|edge) \d+)\): .*, retry failed "
                               r"\(.*\), (\d+) cells left uncovered this lap$")
RETRY_FAILED_EDGE = re.compile(r"^edge (\d+): .*, retry failed, gives up this lap, "
                               r"(\d+) cells left uncovered this lap$")
RETRY = re.compile(r"^lap \d+: retries \d+ parts left by obstacles once: (.*)$")
RETRY_ITEM = re.compile(r"((?:line|edge) \d+) as line (\d+)")
LEFT = re.compile(r", obstacles left (\d+) cells uncovered(?:: (.*))?$")
LEFT_ITEM = re.compile(r"line \d+(?: \(retry of (?:line|edge) \d+\))?|edge \d+")
COVERED = re.compile(r", covered ([\d.]+) of the clean grid, ")
# 관제 v3 문구(cleaning.py _body_refusal · _clean_body_skip, _edge_back_failed). 시험이 f-string으로 지킨다
BODY_SKIP = re.compile(r"^line (\d+): known obstacle at \([-\d.]+, [-\d.]+\) within the body gap "
                       r"\([\d.]+ m\) of (?:the line|the way to its start), skips the line \(.*\), "
                       r"(\d+) cells left, retries once at the end of the lap$")
GIVEN_UP = re.compile(r"^edge (\d+): cannot back off the edge (\d+) times \(.*\), gives up edge \d+ "
                      r"this lap at \([-\d.]+, [-\d.]+\), (\d+) cells left uncovered this lap, "
                      r"goes on with the next leg$")
_SITE = None


def site():
    global _SITE
    if _SITE is None:
        from fleet_core.fleet_map import load_fleet_map
        _SITE = load_fleet_map("v7")
    return _SITE


def footprint():
    from fleet_core.coverage import FOOTPRINT
    return FOOTPRINT


# ---- 몸 다각형과 틈 ----
def body_poly(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in footprint()]


def body_pts(x, y, yaw, step=0.001):
    poly = body_poly(x, y, yaw)
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1], strict=True):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return np.array(out)


def rect_gap(pts, r):
    """점들(N x 2)과 사각형 [x0, y0, x1, y1]의 최소 거리(점이 안이면 0 이하)."""
    x0, y0, x1, y1 = r
    dx = np.maximum(np.maximum(x0 - pts[:, 0], 0.0), pts[:, 0] - x1)
    dy = np.maximum(np.maximum(y0 - pts[:, 1], 0.0), pts[:, 1] - y1)
    inside = -np.minimum.reduce([pts[:, 0] - x0, x1 - pts[:, 0], pts[:, 1] - y0, y1 - pts[:, 1]])
    d = np.where((dx > 0) | (dy > 0), np.hypot(dx, dy), inside)
    return float(d.min())


def in_poly(poly, p):
    cx, cy = p
    inside = False
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1], strict=True):
        if (ay > cy) != (by > cy) and cx < ax + (cy - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def corner_inside(poly, r):
    x0, y0, x1, y1 = r
    return any(in_poly(poly, c) for c in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)))


def object_rect(obj):
    (cx, cy), h = obj["xy"], scenes.BOX_HALF
    return (cx - h, cy - h, cx + h, cy + h)


def object_gap(obj, x, y, yaw):
    """(몸 발자국과 물체의 최소 틈, 물체가 몸 안으로 파고들었는가)."""
    pts, poly = body_pts(x, y, yaw), body_poly(x, y, yaw)
    if obj["shape"] == "box":
        r = object_rect(obj)
        return rect_gap(pts, r), corner_inside(poly, r)
    c = np.array(obj["xy"])
    gap = float(np.hypot(*(pts - c).T).min()) - scenes.CYLINDER_R
    return gap, in_poly(poly, obj["xy"])


def point_object_gap(obj, p):
    """점과 물체 겉면의 거리(안이면 0)."""
    cx, cy = obj["xy"]
    if obj["shape"] == "cylinder":
        return max(0.0, math.hypot(p[0] - cx, p[1] - cy) - scenes.CYLINDER_R)
    h = scenes.BOX_HALF
    return math.hypot(max(abs(p[0] - cx) - h, 0.0), max(abs(p[1] - cy) - h, 0.0))


def solid_gap(x, y, yaw):
    """바깥 벽과 시뮬 진열대에 대한 (최소 틈, 파고듦)."""
    s = site()
    x0, y0, x1, y1 = s.bounds()
    pts, poly = body_pts(x, y, yaw), body_poly(x, y, yaw)
    gap = float(min(pts[:, 1].min() - y0, y1 - pts[:, 1].max(),
                    pts[:, 0].min() - x0, x1 - pts[:, 0].max()))
    inside = False
    for r in [tuple(r) for r in (getattr(s, "sim_shelves", None) or ())]:
        gap = min(gap, rect_gap(pts, r))
        inside = inside or corner_inside(poly, r)
    return gap, inside


# ---- 시각 ----
class SimClock:
    """bag 받은 시각 -> 시뮬 시각(참 자세의 (받은 시각, header 시각)으로 잇는다)."""

    def __init__(self, pairs):
        pairs = sorted(pairs)
        self.recv = [p[0] for p in pairs]
        self.sim = [p[1] for p in pairs]

    def __call__(self, t):
        if not self.recv:
            return t
        i = bisect_left(self.recv, t)
        if i <= 0:
            return self.sim[0] + (t - self.recv[0])
        if i >= len(self.recv):
            return self.sim[-1] + (t - self.recv[-1])
        r0, r1, s0, s1 = self.recv[i - 1], self.recv[i], self.sim[i - 1], self.sim[i]
        return s0 if r1 == r0 else s0 + (s1 - s0) * (t - r0) / (r1 - r0)


def rtf(pairs):
    """(받은 시각, 시뮬 시각) 쌍의 시뮬 구간 / 받은 구간."""
    if len(pairs) < 2:
        return None
    pairs = sorted(pairs)
    wall = pairs[-1][0] - pairs[0][0]
    return None if wall <= 0 else (pairs[-1][1] - pairs[0][1]) / wall


# ---- 사건 ----
def numbered(events, code, kind="line", before=math.inf, after=-math.inf):
    """code 사건(pode3)의 detail이 '<kind> <번호>'로 시작하는 번호들(after < 시각 < before)."""
    out = set()
    for t, c, s, detail in events:
        m = WHAT.match(detail)
        if c == code and s == CLEANER and after < t < before and m and m.group(1) == kind:
            out.add(int(m.group(2)))
    return out


# 관제는 한 처리에서 여러 사건을 같은 시각으로 낸다(예: CLEAN_OBSTACLE_RETRY와 첫 다시 시도 줄의 CLEAN_SENT,
# CLEAN_LINE_DEFERRED와 CLEAN_EDGE_BACK). 사건 목록은 bag에 기록된 차례 그대로이므로 "어떤 사건 뒤"는
# 시각이 아니라 기록 차례로 가린다(12-05 오후 재판 뒤 고침).
def first_index(events, code, pred=None, before=math.inf):
    """code 사건(pode3) 가운데 pred(detail)를 채우는 첫 사건의 기록 차례(before 전만). 없으면 None."""
    return next((i for i, (t, c, s, d) in enumerate(events)
                 if c == code and s == CLEANER and t < before and (pred is None or pred(d))), None)


def count_from(events, k, code):
    """기록 차례 k보다 뒤인 code 사건(pode3) 수. k가 None이면 0."""
    return 0 if k is None else sum(1 for _, c, s, _ in events[k + 1:] if c == code and s == CLEANER)


def count_after(events, first_code, code):
    """첫 first_code 사건(pode3)보다 기록 차례가 뒤인 code 사건 수. first_code 사건이 없으면 0."""
    return count_from(events, first_index(events, first_code), code)


def done_after_sent(events, k, lines, before=math.inf):
    """기록 차례 k 뒤에 보내고(CLEAN_SENT) 그 뒤에 끝낸(CLEAN_LINE_DONE) 줄 번호들(lines 가운데, before 전)."""
    sent, done = set(), set()
    for t, c, s, d in ([] if k is None else events[k + 1:]):
        m = WHAT.match(d)
        if s != CLEANER or t >= before or not m or m.group(1) != "line" or int(m.group(2)) not in lines:
            continue
        n = int(m.group(2))
        if c == "CLEAN_SENT":
            sent.add(n)
        elif c == "CLEAN_LINE_DONE" and n in sent:
            done.add(n)
    return sorted(done)


def first(events, code, source=CLEANER, after=-math.inf):
    return next((t for t, c, s, _ in events if c == code and s == source and t > after), None)


def count(events, code, source=CLEANER):
    return sum(1 for _, c, s, _ in events if c == code and (source is None or s == source))


def alerts(events, obj):
    """CLEAN_OBSTACLE 점을 (물체 알림 수, 헛 알림 점들)로 나눈다. 점 없는 알림은 헛 알림이다."""
    hits, false = 0, []
    for t, c, _, detail in events:
        if c != "CLEAN_OBSTACLE":
            continue
        m = AT.search(detail)
        p = (float(m.group(1)), float(m.group(2))) if m else None
        if obj is not None and p is not None and point_object_gap(obj, p) <= scenes.ALERT_NEAR:
            hits += 1
        else:
            false.append((t, p))
    return hits, false


def rising(samples):
    """(t, bool) 표본에서 거짓 -> 참 바뀐 시각들."""
    out, was = [], False
    for t, v in samples:
        if v and not was:
            out.append(t)
        was = v
    return out


def v2_records(events, before=math.inf):
    """기준 2절 v2 기록(남긴 부분, 다시 시도, 다시 시도 실패, 남은 칸, 덮은 비율). 첫 바퀴(before 전)만."""
    rests, retry_of, retry_t, failed = [], {}, [], []
    for i, (t, c, s, d) in enumerate(events):
        if s != CLEANER or t >= before:
            continue
        if c == "CLEAN_OBSTACLE":
            # i: 기록 차례(12-06, "어떤 사건 뒤"를 차례로 가린다). body: 관제 v3가 몸 틈 안이라 보내지 않고 남긴 줄
            if m := SKIP_REST.match(d):
                rests.append({"line": int(m.group(1)), "cells": int(m.group(2)), "t": t, "i": i,
                              "body": False})
            elif m := BODY_SKIP.match(d):
                rests.append({"line": int(m.group(1)), "cells": int(m.group(2)), "t": t, "i": i,
                              "body": True})
            elif m := RETRY_FAILED_LINE.match(d):
                failed.append({"line": int(m.group(1)), "of": m.group(2), "cells": int(m.group(3)),
                               "t": t, "i": i})
            elif m := RETRY_FAILED_EDGE.match(d):
                failed.append({"line": None, "of": f"edge {m.group(1)}", "cells": int(m.group(2)),
                               "t": t, "i": i})
        elif c == "CLEAN_OBSTACLE_RETRY" and (m := RETRY.match(d)):
            retry_t.append(t)
            for what, n in RETRY_ITEM.findall(m.group(1)):
                retry_of[int(n)] = what
    return rests, retry_of, retry_t, failed


def lap_note(events):
    """첫 CLEAN_LAP_DONE의 (남은 칸, 남은 칸 목록, 덮은 비율). 덧붙임이 없으면 None."""
    d = next((d for _, c, s, d in events if c == "CLEAN_LAP_DONE" and s == CLEANER), None)
    if d is None:
        return None, None, None
    left, cov = LEFT.search(d), COVERED.search(d)
    names = LEFT_ITEM.findall(left.group(2)) if left and left.group(2) else []
    return (int(left.group(1)) if left else None, names if left else None,
            float(cov.group(1)) if cov else None)


# ---- 참 자세 ----
def speeds(truth):
    """참 자세 (t, x, y, yaw)에서 (t, 속도). 0.1 s 넘게 떨어진 앞 표본과 견준다."""
    out, j = [], 0
    for i, (t, x, y, _) in enumerate(truth):
        while j < i and t - truth[j + 1][0] >= 0.1:
            j += 1
        if j < i and t - truth[j][0] > 0:
            out.append((t, math.hypot(x - truth[j][1], y - truth[j][2]) / (t - truth[j][0])))
    return out


def still_spans(speed, t0=-math.inf, t1=math.inf):
    """참 속도가 STOP_V 밑인 채 STOP_S 넘게 이어진 [시작, 끝] 구간들(t0~t1 안)."""
    spans, start, last = [], None, None
    for t, v in speed:
        if not t0 <= t <= t1:
            continue
        if v < STOP_V:
            start = t if start is None else start
            last = t
        else:
            if start is not None and last - start > STOP_S:
                spans.append((start, last))
            start = None
    if start is not None and last - start > STOP_S:
        spans.append((start, last))
    return spans


ODOM_GAP_S = 0.25  # 끼임 창 안 odom 표본 사이 · 창 양 끝과 표본 사이 최대 간격


def wedge_window(odom, s):
    """[s, s + STOP_S] 창이 끼임 창인가: odom 표본이 창 양 끝 ODOM_GAP_S 안에 있고 사이 간격이
    ODOM_GAP_S 이하이며, 모든 표본이 STUCK_ODOM_V 이상. 표본이 성기면 그 창은 쓰지 않는다(False)."""
    ts = [t for t, _ in odom]
    i, j = bisect_left(ts, s - 1e-9), bisect_left(ts, s + STOP_S + 1e-9)
    w = odom[i:j]
    if not w or w[0][0] - s > ODOM_GAP_S + 1e-9 or s + STOP_S - w[-1][0] > ODOM_GAP_S + 1e-9:
        return False
    if any(b[0] - a[0] > ODOM_GAP_S + 1e-9 for a, b in zip(w, w[1:])):
        return False
    return min(v for _, v in w) >= STUCK_ODOM_V


def stuck_onset_odom(speed, odom, t0):
    """적기만 하는 12-05 정의 끼임(12-03 G8b): t0 뒤 참 속도 STOP_V 밑이 STOP_S 넘게 이어진 구간 안에서,
    odom 속도가 1 s 내내(모든 표본) STUCK_ODOM_V 이상인 첫 창의 시작. 창 시작 후보는 구간 시작, 그 안의
    odom 표본 시각, GRID_S 격자(재판 기준 2절 2번)를 모두 합친 것이다."""
    odom = sorted(odom)
    for start, end in still_spans(speed, t0):
        last = end - STOP_S + 1e-9
        grid = [start + GRID_S * k for k in range(int((last - start) / GRID_S) + 1)]
        starts = sorted({start, *grid, *(t for t, _ in odom if start < t <= last)})
        for s in starts:
            if s + STOP_S <= end + 1e-9 and wedge_window(odom, s):
                return s
    return None


def wedge_onset(speed, gaps, t0):
    """재판 기준 1절 끼임 시작: t0 뒤 정지 구간(참 속도 STOP_V 밑이 STOP_S 넘게) 가운데, 원기둥 몸 틈이
    WEDGE_GAP_M 이하인 참 자세 표본이 있고 그 표본부터 구간 끝까지 STOP_S 이상 남은 첫 구간의 그 표본 시각.
    gaps: 원기둥이 놓여 있던 동안의 [(t, 몸 틈)](시각 순)."""
    ts = [t for t, _ in gaps]
    for start, end in still_spans(speed, t0):
        for t, g in gaps[bisect_left(ts, start - 1e-9):]:
            if t > end - STOP_S + 1e-9:
                break
            if g <= WEDGE_GAP_M:
                return t
    return None


def object_present(mover, obj):
    """board_mover.jsonl에서 물체가 놓여 있던 [시작, 끝] 구간, 기록된 자세 차의 최댓값(반올림 없음),
    Gazebo가 알린 첫 모델 자세(x, y), 놓인 시각을 모델 기록에서 잡았는가. 고정 물체라 첫 자세로 잰다.
    놓인 시각은 ok: true인 첫 놓기 응답. 그런 응답이 없으면 첫 놓기 시도 뒤의 첫 모델 기록(재판 기준 1절).
    치운 시각은 ok: true인 첫 치우기 응답. 그런 응답이 없으면 removed_by_model(12-06), 끝으로 치운 시각을 모델
    기록에서 잡았는가를 덧붙인다."""
    tries = [r["t"] for r in mover if r.get("ev") == "place"]
    oks = [r["t"] for r in mover if r.get("ev") == "place" and r.get("ok")]
    # 놓기 시도 전의 모델 기록은 이 판의 물체가 아니므로 자세 · 자세 오차에 넣지 않는다(Codex 1회차).
    # 놓기 시도가 하나도 없으면 모델 기록도 없는 것으로 본다(자세 기록 없음으로 버림, Codex 2회차)
    models = ([r for r in mover if r.get("ev") == "model" and r["t"] >= tries[0]]
              if obj is not None and tries else [])
    placed, from_model = (oks[0] if oks else None), False
    if placed is None and tries:
        placed = next((r["t"] for r in models if r["t"] >= tries[0]), None)
        from_model = placed is not None
    removed = None if placed is None else next(
        (r["t"] for r in mover if r.get("ev") == "remove" and r.get("ok") and r["t"] >= placed), None)
    removed_from_model = False
    if placed is not None and removed is None:
        removed = removed_by_model(mover, models, placed)
        removed_from_model = removed is not None
    pose = (models[0]["x"], models[0]["y"]) if models else None
    err = max((math.hypot(r["x"] - obj["xy"][0], r["y"] - obj["xy"][1]) for r in models), default=0.0)
    return placed, removed, bool(models), err, pose, from_model, removed_from_model


def removed_by_model(mover, models, placed):
    """치우기 응답이 하나도 ok: true가 아닐 때(부르는 쪽이 본다) 모델 기록이 끊긴 시각을 치운 시각으로 본다(12-06).
    규칙(셋 다 채워야 한다. 시각은 board_mover 기록의 t):
    1. placed 뒤 치우기 시도(ev remove)가 하나 이상 있다.
    2. placed 뒤 모델 기록이 하나 이상 있고, 마지막 모델 기록 t_last가 첫 치우기 시도보다 MODEL_PERIOD_S 넘게
       앞서지 않는다. 곧 다음 기록이 와야 할 때(t_last + MODEL_PERIOD_S)가 첫 시도 뒤다: 끊김이 첫 시도 때 시작했다.
       첫 시도 전에 이미 끊긴 것은 자세 기록이 빠진 것이지 치움이 아니다.
    3. 끊김이 판 끝까지 이어진다: board_mover의 마지막 기록(ev end, 끝 뒤 치우기 시도 포함) − t_last ≥ MODEL_GAP_S.
    채우면 t_last(물체를 마지막으로 본 시각)를 돌려준다. 아니면 None(판 끝까지 있다고 본다).
    12-05 재판: v2_1은 ok: true 64.352 s, 마지막 기록 64.2 s. v2_2는 22번 모두 ok: false(첫 시도 63.152 s),
    마지막 기록 63.1 s, 판 끝 163.208 s -> 63.1 s."""
    tries = [r["t"] for r in mover if r.get("ev") == "remove" and r["t"] >= placed]
    seen = [r["t"] for r in models if r["t"] >= placed]
    if not tries or not seen:
        return None
    last, end = max(seen), max(r["t"] for r in mover)
    if last + MODEL_PERIOD_S < min(tries) or end - last < MODEL_GAP_S:
        return None
    return last


# ---- 사실 모으기(순수): 판정과 버림이 읽는다 ----
def facts_of(run, truth, odom, watch, states, events, mover, pairs, bag_end=None):
    """truth: {로봇: [(t, x, y, yaw)]}, odom: [(t, v)], watch: [(t, obstacle, suspect, no_progress)],
    states: [(t, state)], events: [(t, code, source, detail)], mover: board_mover.jsonl 줄들,
    pairs: pode3 참 자세의 (받은 시각, 시뮬 시각)."""
    board = scenes.board_of(run)
    scene = scenes.SCENES.get(board.scene)
    obj = {"shape": scene.shape, "xy": scene.xy} if scene else None
    f = {"run": run, "group": board.group, "rtf": rtf(pairs)}
    # 빠진 기록(기준 1.2 · 2절): 그 기록으로 세는 항목은 0이 아니라 판정 못 함(None)
    expected = ROBOTS if board.fleet else (CLEANER,)
    f["truth_missing"] = [r for r in expected if not truth.get(r)]
    f["watch_missing"] = board.watch != "false" and not watch
    f["states_missing"] = not states
    f["events_missing"] = not any(s == CLEANER and c.startswith("CLEAN_") for _, c, s, _ in events)
    end = bag_end if bag_end is not None else max((t for t, *_ in truth.get(CLEANER, [])),
                                                  default=0.0)
    placed, removed, seen, err, pose, from_model, removed_from_model = object_present(mover, obj)
    # 버림 비교는 반올림하지 않은 차로 한다
    f["object"] = None if obj is None else {
        **obj, "placed": placed, "removed": removed, "model_seen": seen, "model_err": err,
        "model_xy": pose, "placed_from_model": from_model, "removed_from_model": removed_from_model}
    present = (placed, removed if removed is not None else end) if placed is not None else None
    # 몸 틈은 Gazebo가 알린 모델 자세로 잰다. 자세 기록이 없으면 물체 쪽 접촉 · 틈은 모른다(None)
    real = None if obj is None or pose is None else {**obj, "xy": pose}
    unknown_obj = obj is not None and present is not None and real is None
    # 접촉과 틈
    contact, solid_min, obj_min = {r: None for r in f["truth_missing"]}, {}, None
    cleaner_gaps = []  # 물체가 놓여 있던 동안 pode3의 (t, 물체 몸 틈): 재판 기준 1절 끼임
    for robot, seq in truth.items():
        if not seq:
            continue
        hit, least = False, math.inf
        for t, x, y, yaw in seq:
            g, inside = solid_gap(x, y, yaw)
            least = min(least, g)
            hit = hit or inside or g < CONTACT_M
            if real is not None and present and present[0] <= t <= present[1]:
                og, oin = object_gap(real, x, y, yaw)
                if robot == CLEANER:
                    obj_min = og if obj_min is None else min(obj_min, og)
                    cleaner_gaps.append((t, og))
                hit = hit or oin or og < CONTACT_M
        contact[robot] = None if (unknown_obj and not hit) else hit
        solid_min[robot] = None if least == math.inf else round(least, 4)
    f["contact"], f["solid_min_gap"] = contact, solid_min
    f["object_min_gap"] = obj_min  # 반올림 전 값(판정용). 표시만 main에서 반올림
    # 사건
    lap_start = first(events, "CLEAN_LAP_START")
    # 첫 바퀴는 첫 CLEAN_LAP_DONE보다 기록 차례가 앞인 사건이다(12-06: 시각으로 자르면 바퀴 끝과 같은 시각인
    # 앞 차례 사건이 빠진다). lap은 events의 앞부분이라 기록 차례(번호)가 events와 같다
    k_lap = first_index(events, "CLEAN_LAP_DONE")
    lap = events if k_lap is None else events[:k_lap]
    lap_done = None if k_lap is None else events[k_lap][0]
    f["lap_start"], f["lap_done"] = lap_start, lap_done
    f["laps_end"] = first(events, "CLEAN_LAPS_END")
    done = numbered(lap, "CLEAN_LINE_DONE", "line")
    f["lines_done"] = sorted(k for k in done if k < LINES)  # 끝낸 줄
    f["retry_lines_done"] = sorted(k for k in done if k >= LINES)  # 끝낸 다시 시도 줄
    f["lines_deferred"] = sorted(numbered(lap, "CLEAN_LINE_DEFERRED", "line")
                                 | numbered(lap, "CLEAN_LINE_SKIPPED", "line"))
    f["edges_done"] = sorted(numbered(events, "CLEAN_EDGE_LEG_DONE", "edge"))
    f["edges_deferred"] = sorted(numbered(events, "CLEAN_LINE_DEFERRED", "edge"))
    hits, false = alerts(events, obj)
    f["object_alerts"], f["false_alerts"] = hits, [p for _, p in false]
    f["clean_stuck"] = count(events, "CLEAN_STUCK")
    f["edge_back"] = count(events, "CLEAN_EDGE_BACK")
    f["clean_no_progress"] = count(events, "CLEAN_NO_PROGRESS")
    f["isolated"] = count(events, "ROBOT_ISOLATED", None)
    f["cleaner_goal_failed"] = count(events, "GOAL_FAILED")
    f["shipped"] = count(events, "ORDER_SHIPPED", None)
    # v2 기록(기준 2절): 남긴 부분 · 다시 시도 · 다시 시도 실패 · 남은 칸 · 덮은 비율
    rests, retry_of, retry_t, failed = v2_records(lap)
    f["rests"] = rests
    f["retries"] = len(retry_t)
    f["retry_of"] = {str(n): what for n, what in sorted(retry_of.items())}  # 다시 시도 줄 -> 원래 줄
    # 첫 다시 시도 사건보다 기록 차례가 뒤인 것만 센다. 관제는 첫 다시 시도 줄을 그 사건과 같은 시각에
    # 보낸다(12-05 오후 재판 v1_1: 둘 다 122.5 s)
    k_retry = first_index(lap, "CLEAN_OBSTACLE_RETRY", RETRY.match)
    f["retry_sent"] = (sorted(numbered(lap[k_retry + 1:], "CLEAN_SENT", "line") & set(retry_of))
                       if k_retry is not None else [])
    # 다시 시도 사건 뒤에 보내고 그 뒤에 끝낸 다시 시도 줄(차례를 본다)
    f["retry_done_after"] = done_after_sent(lap, k_retry, set(retry_of))
    f["retry_failed"] = failed
    f["cells_left"], f["left_names"], f["covered"] = lap_note(events)
    unknown = f["watch_missing"]
    f["detections"] = None if unknown else len(rising([(t, o) for t, o, _, _ in watch]))
    suspect_t = rising([(t, s) for t, _, s, _ in watch])
    f["suspects"] = None if unknown else len(suspect_t)
    f["suspect_first"] = None if unknown or not suspect_t else suspect_t[0]  # 의심 시각(적기만)
    np_times = rising([(t, n) for t, _, _, n in watch])
    f["no_progress"] = None if unknown else len(np_times)
    f["blocked_reports"] = (None if f["states_missing"]
                            else len(rising([(t, s == "BLOCKED") for t, s in states])))
    # 운반 로봇 몸 가까이의 헛 알림(V6)
    far = 0
    for t, p in false:
        bodies = [min(seq, key=lambda s: abs(s[0] - t)) for r, seq in truth.items()
                  if r != CLEANER and seq]
        near = p is not None and any(
            float(np.hypot(*(body_pts(x, y, yaw, 0.005) - np.array(p)).T).min()) <= scenes.ALERT_NEAR
            for _, x, y, yaw in bodies)
        far += 0 if near else 1
    # 참 자세가 빠진 운반 로봇이 있으면 그 곁 알림인지 모른다: 헛 알림이 있으면 판정 못 함
    missing_transports = [r for r in f["truth_missing"] if r != CLEANER]
    f["false_alerts_far_from_transports"] = None if (missing_transports and far) else far
    # 물체 앞에서 섬
    sp = speeds(truth.get(CLEANER, []))
    f["stopped_before_object"] = None if unknown_obj else False
    if real is not None and present:
        for a, b in still_spans(sp, *present):
            gaps = [object_gap(real, x, y, yaw)[0] for t, x, y, yaw in truth[CLEANER] if a <= t <= b]
            if gaps and GAP_MIN <= min(gaps) <= LOOK_M:
                f["stopped_before_object"] = True
                break
    # V7: 처음 미룬 뒤 가장자리 선 위였는가, 큐가 빈 뒤 한 번 다시 보냈는가
    # 미룸 · 후진 · 다시 보냄은 첫 바퀴 안(lap, 기록 차례)만 본다(12-06)
    defer_i = first_index(lap, "CLEAN_LINE_DEFERRED",
                          lambda d: WHAT.match(d) and WHAT.match(d).groups() == ("edge", "1"))
    defer_t = None if defer_i is None else lap[defer_i][0]
    f["on_edge_after_defer"] = None
    if defer_t is not None and truth.get(CLEANER):
        _, x, y, _ = min(truth[CLEANER], key=lambda s: abs(s[0] - defer_t))
        f["on_edge_after_defer"] = _on_edge((x, y))
    # 미룬 뒤(기록 차례)의 후진만 센다. 관제는 미룸과 같은 시각에 후진을 보낸다(재판 v7_1: 134.804 s)
    f["edge_back_after_defer"] = count_from(lap, defer_i, "CLEAN_EDGE_BACK")
    resends, consistent = edge_resends(lap, 1, defer_i)
    f["edge1_resends"] = len(resends)
    f["edge1_resend_times"] = [t for t, _, _ in resends]
    f["edge1_resend_indices"] = [i for _, _, i in resends]  # 기록 차례(retry failed가 그 뒤인가)
    # 가장자리 큐가 빈 뒤(미룬 다리를 다시 넣을 때) 보냈는가. 사건이 큐로 설명되지 않으면 None
    f["edge1_resend_after_queue"] = (None if not consistent else
                                     bool(resends) and all(refill for _, refill, _ in resends))
    # 관제 v3(clean_edge_back_limit): 물러나기가 한도만큼 거절 · 실패해 가장자리 다리를 포기했다(첫 바퀴)
    f["edge_back_given_up"] = [
        {"edge": int(m.group(1)), "tries": int(m.group(2)), "cells": int(m.group(3)), "t": t, "i": i}
        for i, (t, c, s, d) in enumerate(lap)
        if c == "CLEAN_EDGE_BACK_GIVEN_UP" and s == CLEANER and (m := GIVEN_UP.match(d))]
    g1 = next((x for x in f["edge_back_given_up"] if x["edge"] == 1), None)
    f["edge1_given_up_after_defer"] = (g1 is not None and defer_i is not None
                                       and g1["i"] > defer_i)
    # 포기한 뒤(기록 차례) 첫 바퀴에 edge 1을 다시 보낸 수
    f["edge1_sent_after_give_up"] = 0 if g1 is None else sum(
        1 for t, c, s, d in lap[g1["i"] + 1:] if c == "CLEAN_SENT" and s == CLEANER
        and (m := WHAT.match(d)) and m.groups() == ("edge", "1"))
    # 관제 v3 (b): 포기한 뒤 가장자리를 벗어나는 첫 구간이 쓸기 검사를 못 지나면 서 있는다(CLEAN_EDGE_STRANDED).
    # 서 있던 시간(s) = 포기부터 그 뒤(기록 차례) 첫 CLEAN_SENT까지, 보냄이 없으면 마지막 사건 기록까지
    after = [] if g1 is None else events[g1["i"] + 1:]
    j = next((j for j, (_, c, s, _) in enumerate(after) if c == "CLEAN_SENT" and s == CLEANER), None)
    f["edge1_left_after_give_up"] = None if g1 is None else j is not None
    f["edge1_stood_after_give_up_s"] = (None if g1 is None else round(
        (events[-1][0] if j is None else after[j][0]) - g1["t"], 3))
    # 포기부터 떠날 때까지 edge 1의 CLEAN_EDGE_STRANDED만(다른 가장자리 · 떠난 뒤는 세지 않는다)
    f["edge1_stranded"] = None if g1 is None else any(
        c == "CLEAN_EDGE_STRANDED" and s == CLEANER and d.startswith("edge 1:")
        for _, c, s, d in after[:j])
    # V8b: 끼임(재판 기준 1절)과 진행 없음. 12-05 정의(odom) 끼임은 적기만 한다
    onset = (wedge_onset(sp, sorted(cleaner_gaps), present[0])
             if present and real is not None and obj["shape"] == "cylinder" else None)
    f["stuck_onset"] = onset
    f["stuck_onset_odom"] = stuck_onset_odom(sp, odom, present[0]) if present else None
    f["no_progress_after_onset"] = (None if onset is None or unknown else
                                    next((t - onset for t in np_times if t >= onset), None))
    # 12-07 사용자 지시(G9 재판): 로봇의 끼임 알림도 읽는다. 로봇이 NO_PROGRESS로 goal을 끝내면 관제가
    # CLEAN_NO_PROGRESS를 낸다. 끼임 시작 뒤 첫 알림까지(s). 판정은 static_watch no_progress와 이 둘 중 이른 쪽
    np_events = [t for t, c, s, _ in events if c == "CLEAN_NO_PROGRESS" and s == CLEANER]
    f["clean_no_progress_after_onset"] = (None if onset is None or f["events_missing"] else
                                          next((t - onset for t in sorted(np_events) if t >= onset),
                                               None))
    alerts_after = [x for x in (f["no_progress_after_onset"], f["clean_no_progress_after_onset"])
                    if x is not None]
    f["stuck_alert_after_onset"] = min(alerts_after) if alerts_after else None
    f["suspect_after_onset"] = (None if onset is None or unknown else
                                next((t - onset for t, _, s, _ in watch if s and t >= onset), None))
    # 진행 없음보다 기록 차례가 뒤인 보냄(같은 시각 포함)
    f["sent_after_no_progress"] = count_after(events, "CLEAN_NO_PROGRESS", "CLEAN_SENT")
    # edge 1 끝점 예외는 첫 CLEAN_SENT edge 1 뒤의 참 자세만 본다(재판 기준 2절 1번)
    sent1 = next((t for t, c, s, d in events if c == "CLEAN_SENT" and s == CLEANER
                  and (m := WHAT.match(d)) and m.group(1) == "edge" and int(m.group(2)) == 1), None)
    f["edge1_sent"] = sent1
    f["edge1_end_reached"] = (False if sent1 is None else
                              _reached_edge1_end([p for p in truth.get(CLEANER, []) if p[0] > sent1]))
    return f


def edge_resends(events, k, defer_i):
    """cleaning.py _clean_edge의 가장자리 큐를 사건으로 되짚어, 기록 차례 defer_i 뒤 다리 k를 다시 보낸 것들
    [(시각, 큐가 빈 뒤 미룬 다리를 다시 넣어 보냈는가, 기록 차례)]과 사건이 그 큐로 설명되는지를 돌려준다.
    큐는 바퀴마다 [0, 1, 2, 3]이고 보낼 때(CLEAN_SENT) 앞에서 빠진다. 미룸(CLEAN_LINE_DEFERRED)은 기다림으로,
    포기(CLEAN_LINE_SKIPPED, 다시 막힌 retry failed)는 빠짐으로 간다. 큐가 비어야 기다림을 다시 넣는다
    (cleaning.py _clean_edge). 비키기 등으로 거둔 다리(끝 · 미룸 사건 없이 같은 다리를 다시 보냄)는
    _clean_requeue가 큐 맨 앞에 되돌린 것으로 보고 다시 보냄으로 세지 않는다."""
    queue, waiting, inflight, out, ok, refilled = list(range(EDGES)), [], None, [], True, set()
    for i, (t, c, s, d) in enumerate(events):
        if s != CLEANER:
            continue
        w = WHAT.match(d)
        j = int(w.group(2)) if w and w.group(1) == "edge" else None
        if c == "CLEAN_OBSTACLE" and (m := RETRY_FAILED_EDGE.match(d)):
            c, j = "CLEAN_LINE_SKIPPED", int(m.group(1))
        if j is None:
            continue
        if c == "CLEAN_EDGE_BACK_GIVEN_UP":
            # 관제 v3: 물러나기 한도에 닿아 이 바퀴에서 포기한 다리(_edge_back_failed가 큐 · 기다림에서 뺀다)
            for q in (queue, waiting):
                if j in q:
                    q.remove(j)
            continue
        if c == "CLEAN_SENT":
            if inflight == j:
                continue  # 거둔 다리를 맨 앞에서 다시 보냄
            if inflight is not None:
                ok = False  # 앞 다리의 끝 · 미룸 없이 다른 다리를 보냄
            if not queue and j in waiting:
                queue, waiting = sorted(waiting), []
                refilled = set(queue)  # 빈 큐에 다시 넣은 묶음
            refill = j in refilled
            if queue and queue[0] == j:
                queue.pop(0)
            else:
                ok = False
            inflight = j
            if j == k and defer_i is not None and i > defer_i:
                out.append((t, refill, i))
        elif c in ("CLEAN_EDGE_LEG_DONE", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED"):
            if inflight == j:
                inflight = None
            elif j in queue:
                queue.remove(j)  # 보내지 않고 미룸(기억한 점 둘레)
            elif c != "CLEAN_EDGE_LEG_DONE" and not queue and j in waiting:
                queue, waiting = sorted(waiting), []  # 다시 넣은 뒤 보내지 않고 미룸
                refilled = set(queue)
                queue.remove(j)
            else:
                ok = False
            if c == "CLEAN_LINE_DEFERRED" and j not in waiting:
                waiting.append(j)
    return out, ok


def _on_edge(p):
    from fleet_core.traffic.zone.cleaning import CleanPlan
    return bool(CleanPlan(site()).on_edge(p))


def _reached_edge1_end(seq):
    from fleet_core import coverage
    end = coverage.make_plan(site()).edges[1][-1]
    return any(math.hypot(x - end[0], y - end[1]) <= ARRIVE_M for _, x, y, _ in seq)


# ---- 버림(기준 1.2절)과 판정(3절) ----
def discard(f):
    why = []
    if f["rtf"] is None or f["rtf"] < RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {RTF_MIN}")
    o = f["object"]
    if o is not None and (not o["model_seen"] or o["model_err"] > POSE_TOL):
        why.append(f"object pose not recorded or off by {o['model_err']} m")
    if f["group"] == "V8b" and f["stuck_onset"] is None and not why:
        why.append("no stuck onset (V8b needs a wedge)")
    return why


def _all(*values):
    """합격(True) · 불합격(False) · 판정 못 함(None)을 묶는다: 불합격이 하나라도 있으면 False."""
    if any(v is False for v in values):
        return False
    return None if any(v is None for v in values) else True


def _zero(n):
    return None if n is None else n == 0


def _line_checks(f, ev, must, may):
    """V1 · V3 줄 조건. must: 끝내지 못하고 남긴 부분을 알렸어야 하는 줄, may: 어느 쪽도 되는 줄."""
    done = set(f["lines_done"])
    rest_lines = {r["line"] for r in f["rests"]}
    retry_line = {what: int(n) for n, what in f["retry_of"].items()}
    failed_of = {x["of"] for x in f["retry_failed"] if x["line"] is not None}
    left = f["left_names"]
    c = {"other_lines_done": ev(set(range(LINES)) - must - may <= done)}
    for k in sorted(must):
        what = f"line {k}"
        c[f"line{k}_not_done"] = ev(k not in done)
        c[f"line{k}_rest_alert"] = ev(k in rest_lines)
        c[f"line{k}_retry_sent"] = ev(what in retry_line and retry_line[what] in f["retry_sent"])
        c[f"line{k}_retry_failed"] = ev(what in failed_of)
        c[f"line{k}_retry_in_left"] = (ev(None) if left is None else
                                       ev(any(f"(retry of {what})" in x for x in left)))
    return c


def judge(f):
    g = f["group"]
    missing = f["events_missing"]

    def ev(v):
        """관제 사건으로 세는 항목: 사건 기록이 비면 판정 못 함(기준 1.2절)."""
        return None if missing else v

    laps_end_in = ev(f["laps_end"] is not None and f["laps_end"] <= scenes.LIMIT_S)
    done = set(f["lines_done"])
    no_contact = _all(*(None if v is None else not v for v in f["contact"].values()))
    # 물체가 선 동안 참 자세 · 모델 자세가 없어 최소 틈을 못 구하면 판정 못 함
    gap_ok = None if f["object_min_gap"] is None else f["object_min_gap"] >= GAP_MIN
    np0 = _all(_zero(f["no_progress"]), ev(f["clean_no_progress"] == 0))
    object_common = dict(contact_0=no_contact, object_gap_ge_10mm=gap_ok,
                         object_alerts_ge_1=ev(f["object_alerts"] >= 1),
                         false_alerts_0=ev(not f["false_alerts"]))
    c = {}
    if g in ("V1", "V3"):
        must, may = ({6}, {7}) if g == "V1" else ({1, 2}, {3})
        c.update(object_common)
        c.update(_line_checks(f, ev, must, may))
        c.update(retries_1=ev(f["retries"] == 1), no_progress_0=np0,
                 clean_stuck_0=ev(f["clean_stuck"] == 0), laps_end_in_15_min=laps_end_in)
    elif g == "V2":
        retry_line = {what: int(n) for n, what in f["retry_of"].items()}
        retried = set(f["retry_done_after"])
        covered = all(k in done or retry_line.get(f"line {k}") in retried for k in range(LINES))
        c.update(object_common)
        c.update(line6_rest_alert=ev(6 in {r["line"] for r in f["rests"]}),
                 retry_failed_0=ev(not f["retry_failed"]),
                 cells_left_0=ev(None if f["cells_left"] is None else f["cells_left"] == 0),
                 lines_done_or_retried=ev(covered), no_progress_0=np0,
                 clean_stuck_0=ev(f["clean_stuck"] == 0))
    elif g == "V5":
        c.update(detections_0=_zero(f["detections"]), blocked_reports_0=_zero(f["blocked_reports"]),
                 alerts_0=ev(f["object_alerts"] == 0 and not f["false_alerts"]), no_progress_0=np0,
                 suspects_0=_zero(f["suspects"]), contact_0=no_contact,
                 all_lines_done=ev(set(range(LINES)) <= done),
                 edges_4_of_4=ev(set(range(EDGES)) <= set(f["edges_done"])),
                 laps_end_in_15_min=laps_end_in)
    elif g == "V6":
        c.update(shipped_8=ev(f["shipped"] >= 8), isolated_0=ev(f["isolated"] == 0),
                 cleaner_goal_failed_0=ev(f["cleaner_goal_failed"] == 0), contact_0=no_contact,
                 no_progress_0=np0,
                 false_alerts_far_from_transports_0=ev(_zero(f["false_alerts_far_from_transports"])))
    elif g == "V7":
        e1_failed = [x for x in f["retry_failed"] if x["of"] == "edge 1" and x["line"] is None]
        resent_i = f["edge1_resend_indices"]
        given = next((x for x in f["edge_back_given_up"] if x["edge"] == 1), None)
        c.update(object_common)
        c.update(stopped_before_object=f["stopped_before_object"],
                 edge1_not_done=ev(1 not in f["edges_done"]), no_progress_0=np0,
                 all_lines_done=ev(set(range(LINES)) <= done),
                 edges_0_3_done=ev({0, 3} <= set(f["edges_done"])), laps_end_in_15_min=laps_end_in,
                 edge1_deferred=ev(1 in f["edges_deferred"]))
        if given is None:
            # 물러난 뒤 큐가 비면 한 번 다시 보내고 다시 막혀 포기하는 길(12-05 기준 그대로)
            c.update(backed_off_if_on_edge=ev((not f["on_edge_after_defer"])
                                              or f["edge_back_after_defer"] >= 1),
                     clean_stuck_le_1=ev(f["clean_stuck"] <= 1),
                     edge1_resent_once_after_queue=ev(f["edge1_resends"] == 1
                                                      and f["edge1_resend_after_queue"]),
                     edge1_retry_failed=ev(bool(e1_failed)),
                     # 첫 다시 보냄보다 기록 차례가 뒤인 retry failed(12-06: 시각 비교에서 바꿈)
                     edge1_retry_failed_after_resend=ev(bool(resent_i) and any(
                         x["i"] > resent_i[0] for x in e1_failed)),
                     edge1_retry_failed_cells_gt_0=ev(any(x["cells"] > 0 for x in e1_failed)))
        else:
            # 관제 v3 포기 길(clean_edge_back_limit): 미룬 뒤 물러나기가 한도만큼 거절 · 실패해 edge 1을 이 바퀴에서
            # 포기하고(남은 칸) 다음 다리로 갔다. 위 길의 물러남 · 다시 보냄 · retry failed · CLEAN_STUCK ≤ 1 대신 본다
            left = f["left_names"]
            c.update(edge1_back_given_up_after_defer=ev(f["edge1_given_up_after_defer"]),
                     clean_stuck_le_give_up_tries=ev(f["clean_stuck"] <= given["tries"]),
                     edge1_given_up_cells_gt_0=ev(given["cells"] > 0),
                     edge1_in_left=ev(None) if left is None else ev("edge 1" in left),
                     edge1_not_sent_after_give_up=ev(f["edge1_sent_after_give_up"] == 0))
    elif g == "V8b":
        # static_watch no_progress와 로봇 끼임 알림(CLEAN_NO_PROGRESS) 중 이른 쪽(12-07 사용자 지시)
        after = f["stuck_alert_after_onset"]
        c.update(no_progress_within_5s=(after <= NO_PROGRESS_WITHIN if after is not None else
                                        None if f["watch_missing"] or missing else False),
                 clean_no_progress_1=ev(f["clean_no_progress"] == 1),
                 edge1_not_done=ev(1 not in f["edges_done"] or f["edge1_end_reached"]),
                 no_sent_after_no_progress=ev(f["sent_after_no_progress"] == 0))
    verdict = _all(*c.values())
    return {"checks": c, "pass": verdict is True,
            "verdict": {True: "pass", False: "fail", None: "undetermined"}[verdict]}


# ---- 판 폴더 읽기 ----
def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def _stamp(s):
    return s.sec + s.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load(run_dir: Path) -> dict:
    topics = ["/central/events", "/pode3/odom", "/pode3/FollowWall/static_watch", "/pode3/state",
              *[f"/{r}/sim/truth" for r in ROBOTS]]
    bag = read_bag(run_dir / "bag", topics)
    pairs = [(t, _stamp(m.header.stamp)) for t, m in bag["/pode3/sim/truth"]]
    clock = SimClock(pairs)
    truth = {r: [(_stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                  _yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]]
             for r in ROBOTS if bag[f"/{r}/sim/truth"]}
    odom = [(clock(t), math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y))
            for t, m in bag["/pode3/odom"]]
    watch = [(clock(t), m.obstacle, m.suspect, m.no_progress)
             for t, m in bag["/pode3/FollowWall/static_watch"]]
    states = [(clock(t), m.state) for t, m in bag["/pode3/state"]]
    events = [(_stamp(m.stamp) or clock(t), m.code, m.source, m.detail)
              for t, m in bag["/central/events"]]
    mover_file = run_dir / "board_mover.jsonl"
    mover = ([json.loads(x) for x in mover_file.read_text(encoding="utf-8").splitlines() if x.strip()]
             if mover_file.exists() else [])
    return facts_of(run_dir.name, truth, odom, watch, states, events, mover, pairs)


def shown(f):
    """기록용 사실: 물체 최소 틈만 0.1 mm로 반올림(판정은 반올림 전 값으로 끝남). mm 값도 함께(재판 기준 2절 4번)."""
    g = f.get("object_min_gap")
    return {**f, "object_min_gap": None if g is None else round(g, 4),
            "object_min_gap_mm": None if g is None else round(g * 1000, 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--check", action="store_true", help="버릴 판이면 끝 코드 3")
    a = ap.parse_args()
    rows, bad = [], 0
    for run in a.runs:
        f = load(run)
        why = discard(f)
        if a.check:
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "discard": why}, ensure_ascii=False))
            if why:
                sys.exit(3)
            continue
        row = {"facts": shown(f), "discard": why, **({} if why else judge(f))}
        rows.append(row)
        bad += bool(why) or row["verdict"] in ("fail", "undetermined")
        print(json.dumps({"run": run.name, "discard": why, "pass": row.get("pass"),
                          "verdict": row.get("verdict")}, ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows),
                          encoding="utf-8")
    if bad:
        sys.exit(4)


if __name__ == "__main__":
    main()
