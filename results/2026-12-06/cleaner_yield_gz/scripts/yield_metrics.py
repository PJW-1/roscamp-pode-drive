#!/usr/bin/env python3
"""청소 로봇 비키기 지표(G9b-a, 2026-12-06). 판 폴더의 bag(mcap)을 읽는다(12-05 analyze.py와 같은 기록).

    python3 yield_metrics.py <판 폴더>... [--json out.jsonl] [--summary out.md] [--csv out.csv]
    python3 yield_metrics.py --check <판 폴더>        # 버릴 판(실시간 비 < 0.9)이면 까닭을 찍고 끝 코드 3

시각은 모두 시뮬 시각이다. 위치는 Gazebo 참 자세(/podeN/sim/truth), 사건은 /central/events(기록 차례 그대로)다.
정의는 README.md 4절과 아래 함수 설명이 같다. 요약:

- 비키기 사건(yield episode): 청소 로봇(pode3)의 CLEAN_YIELD · CLEAN_LINE_WAIT · CLEAN_LINE_DEFERRED ·
  CLEAN_LINE_SKIPPED · CLEAN_HOME 가운데 detail에 운반 로봇 이름(pode1, pode2)이 든 사건이 사건을 연다.
  연 뒤 처음 나오는 비키기 다리가 아닌 CLEAN_SENT(줄 · 우회 · 가장자리 · 나가기 · 돌아오기 · 집 칸 들어가기)가
  "다시 감(resume)"이다. 다시 감 뒤 MERGE_S 안에 다음 비키기 사건이 열리면 한 사건으로 잇는다
  (선 채 다가옴으로 같은 줄을 0.1 s마다 거두고 다시 보내는 것을 사건 하나로 센다).
- 청소 로봇이 가려던 길 P: 사건을 연 사건이 기다림 · 미룸 · 포기이고 detail이 "line k"로 시작하면 줄 k 전체, 줄 k를 가던 중이면 지금 자리에서
  줄 끝까지(줄 위 발), 가장자리 다리 k를 가던 중이면 그 다리의 남은 꺾은선, 그 밖은 사건 시작 때 청소 로봇 자리 한 점.
- 겹침 구역: P에서 CONFLICT_M(0.18 m = clean_conflict_reach_m 기본값) 안. 운반 로봇 중심이 그 안에 들어오면
  "닿음(enter)", 들어온 뒤 CONFLICT_M + EXIT_MARGIN_M 밖으로 나가면 "떠남(exit)".
  사건의 겹침 구간 = 사건 시작을 품거나 사건 시작 뒤 HORIZON_S 안에 시작하는 첫 구간(운반 로봇은 사건을 연 로봇).
- 비키기 앞섬(lead) = 닿음 − 사건 시작. 음수면 운반 로봇이 이미 겹침 구역 안이었다. 구간이 없으면 None
  (운반 로봇이 HORIZON_S 안에 P 둘레에 오지 않았다 = 비킬 까닭이 길 겹침이 아니었거나 너무 일렀다).
- 다시 감 늦음(resume delay) = 다시 감 − 떠남. 다시 감 늦음의 운반 로봇은 다시 감 전 마지막 비키기 사건이
  이름 댄 로봇이다(그 로봇의 겹침 구간을 같은 규칙으로 구한다). 음수면 운반 로봇이 떠나기 전에 다시 갔다.
- 만남 꼴: P 방향(점 하나면 사건 시작 때 청소 로봇 몸 방향)과, 겹침 구간(안 떠나면 판 끝까지, 없으면 HORIZON_S 창)에서 운반 로봇이
  P에 가장 가까웠던 때 앞뒤 1 s의 운반 로봇 이동 방향 사이 각. 45도 이하 같은 방향(same), 135도 이상
  마주 옴(opposite), 그 사이 가로지름(crossing). 운반 로봇이 그 2 s에 MOVE_M 밑으로 움직이면 서 있음(stationary).
- 비키기 없는 스침(pass): 모든 비키기 사건 창(시작 ~ 다시 감) 밖에서 청소 로봇과 운반 로봇 중심 거리가 PASS_M 안인
  구간(창에 걸친 구간은 창 밖 부분만).
  꼴은 가장 가까웠던 때의 청소 로봇 몸 방향과 운반 로봇 이동 방향으로 같은 규칙.
- 정지 비율: 첫 바퀴(CLEAN_LAP_START ~ CLEAN_LAP_DONE) 동안 청소 로봇 참 속도가 STOP_V 밑인 시간 / 바퀴 시간.
- 덮음: (1) 관제가 CLEAN_LAP_DONE에 적은 "covered X of the clean grid", (2) 참 자세 줄 덮음: 줄 k를
  LINE_STEP_M 간격 점으로 나눠, 줄 · 우회 다리를 가는 동안(CLEAN_SENT line/detour부터 다음 청소 사건까지)
  청소 로봇 중심이 LINE_TOL_M 안에 온 점의 비율. 아래 통로(scenes.LOWER_AISLE) · P-3 줄(scenes.P3_LINES)은
  그 줄들의 길이 가중 비율.
- 로봇 사이 최소 몸 틈: 두 로봇 발자국(fleet_core.coverage.FOOTPRINT) 다각형 사이 최소 거리(겹치면 0).
  같은 때의 표본은 SAMPLE_PAIR_S 안의 가장 가까운 표본으로 짝짓는다(PAIR_EXACT_M 밖은 근삿값). 접촉 = 몸 틈이
  CONTACT_M 밑으로 내려간 횟수
  (로봇 쌍마다, 벽 · 시뮬 진열대도 로봇마다). 모두 0이어야 한다.
- 바퀴 시간 = 첫 CLEAN_LAP_DONE − 첫 CLEAN_LAP_START. 출고 = ORDER_SHIPPED 수, 출고 끝 = 마지막 ORDER_SHIPPED 시각.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes  # noqa: E402

CONFLICT_M = 0.18  # 겹침 구역 반폭(clean_conflict_reach_m 기본값, 칸이 바꿔도 지표는 이 값으로 고정)
EXIT_MARGIN_M = 0.05  # 떠남은 CONFLICT_M + 이만큼 밖(clean_yield_margin_m과 같게)
HORIZON_S = 60.0  # 사건 시작 뒤 이 안에 시작하는 겹침 구간만 그 사건의 것
MERGE_S = 2.0  # 다시 감 뒤 이 안에 열린 비키기 사건은 앞 사건에 잇는다
PASS_M = 0.40  # 비키기 없는 스침: 두 중심 거리
MOVE_M = 0.02  # 앞뒤 1 s 이동이 이것 밑이면 서 있음
HEADING_HALF_S = 1.0
SAME_DEG, OPPOSITE_DEG = 45.0, 135.0
STOP_V = 0.01  # 참 속도가 이것 밑이면 섰다(12-05 analyze.py와 같음)
LINE_TOL_M = 0.03
LINE_STEP_M = 0.01
CONTACT_M = 0.005  # 12-05 analyze.py와 같음
SAMPLE_PAIR_S = 0.05
PAIR_EXACT_M = 0.30  # 중심 거리 − 발자국 반경 둘이 이 안이면 다각형으로 정확히 잰다
NEAR_SOLID_M = 0.12  # 중심이 벽 · 진열대에서 이 안일 때만 몸 틈을 정확히 잰다(발자국 반경 0.085 m)
RTF_MIN = 0.9
CLEANER = scenes.CLEANER
TRANSPORTS = scenes.TRANSPORTS
ROBOTS = (*TRANSPORTS, CLEANER)
# 관제 사건 문구(pc/fleet_core/fleet_core/traffic/zone/cleaning.py). 시험이 그 파일에서 다시 확인한다
OPEN_CODES = ("CLEAN_YIELD", "CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED", "CLEAN_HOME")
KIND_OF = {"CLEAN_YIELD": "yield", "CLEAN_LINE_WAIT": "wait", "CLEAN_LINE_DEFERRED": "wait",
           "CLEAN_LINE_SKIPPED": "wait", "CLEAN_HOME": "home"}
RANK = {"wait": 0, "yield": 1, "home": 2}
YIELD_LEGS = ("yield", "edge_back")  # cleaning.py YIELD, EDGE_BACK: CLEAN_SENT detail 첫 낱말
CLEAN_LEGS = ("line", "detour")  # 참 자세 줄 덮음에 쓰는 다리
ROBOT = re.compile(r"\b(" + "|".join(TRANSPORTS) + r")\b")
WHAT = re.compile(r"^(line|edge|detour) (\d+)\b")
LEG_END_CODES = ("CLEAN_SENT", "CLEAN_LINE_DONE", "CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LAP_DONE",
                 "CLEAN_EDGE_LEG_DONE", "CLEAN_LINE_DEFERRED", "CLEAN_OBSTACLE", "CLEAN_NO_PROGRESS")
COVERED = re.compile(r", covered ([\d.]+) of the clean grid")


# ---- 기하 ----
def seg_point_gap(p, a, b) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    s = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
    return math.hypot(p[0] - ax - s * dx, p[1] - ay - s * dy)


def path_gap(p, pts) -> float:
    """점과 꺾은선(점 하나면 그 점)의 최소 거리."""
    if len(pts) == 1:
        return math.dist(p, pts[0])
    return min(seg_point_gap(p, a, b) for a, b in zip(pts, pts[1:]))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def segs_cross(a, b, c, d) -> bool:
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0) and d1 * d2 < 0 and d3 * d4 < 0


def seg_seg_gap(a, b, c, d) -> float:
    if segs_cross(a, b, c, d):
        return 0.0
    return min(seg_point_gap(a, c, d), seg_point_gap(b, c, d), seg_point_gap(c, a, b),
               seg_point_gap(d, a, b))


def in_poly(poly, p) -> bool:
    cx, cy = p
    inside = False
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
        if (ay > cy) != (by > cy) and cx < ax + (cy - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def poly_gap(p, q) -> float:
    """두 다각형 사이 최소 거리. 겹치면 0."""
    if any(in_poly(q, v) for v in p) or any(in_poly(p, v) for v in q):
        return 0.0
    pe, qe = list(zip(p, p[1:] + p[:1])), list(zip(q, q[1:] + q[:1]))
    return min(seg_seg_gap(a, b, c, d) for a, b in pe for c, d in qe)


def footprint():
    from fleet_core.coverage import FOOTPRINT
    return FOOTPRINT


def body_poly(x, y, yaw, fp=None):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in (fp or footprint())]


def angle_deg(u, v) -> float:
    nu, nv = math.hypot(*u), math.hypot(*v)
    c = (u[0] * v[0] + u[1] * v[1]) / (nu * nv)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def encounter_class(cleaner_dir, transport_dir) -> str:
    """두 방향 사이 각으로 same / crossing / opposite. 운반 로봇 방향이 None이면 stationary."""
    if transport_dir is None:
        return "stationary"
    a = angle_deg(cleaner_dir, transport_dir)
    return "same" if a <= SAME_DEG else "opposite" if a >= OPPOSITE_DEG else "crossing"


# ---- 참 자세 표본 ----
class Track:
    """한 로봇의 참 자세 [(t, x, y, yaw)](시각 순)."""

    def __init__(self, seq):
        self.seq = sorted(seq)
        self.ts = [s[0] for s in self.seq]

    def __bool__(self):
        return bool(self.seq)

    def at(self, t, within=math.inf):
        """t에 가장 가까운 표본. within보다 멀면 None."""
        if not self.seq:
            return None
        i = bisect_left(self.ts, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.seq)), key=lambda j: abs(self.ts[j] - t))
        return self.seq[best] if abs(self.ts[best] - t) <= within else None

    def between(self, t0, t1):
        return self.seq[bisect_left(self.ts, t0):bisect_left(self.ts, t1 + 1e-9)]

    def heading(self, t, half=HEADING_HALF_S):
        """[t − half, t + half]의 이동 방향(단위 아님). 이동이 MOVE_M 밑이면 None."""
        a, b = self.at(t - half), self.at(t + half)
        if a is None or b is None:
            return None
        d = (b[1] - a[1], b[2] - a[2])
        return d if math.hypot(*d) >= MOVE_M else None


def speeds(seq):
    """참 자세 (t, x, y, yaw)에서 (t, 속도). 0.1 s 넘게 떨어진 앞 표본과 견준다(12-05 analyze.py와 같음)."""
    out, j = [], 0
    for i, (t, x, y, _) in enumerate(seq):
        while j < i and t - seq[j + 1][0] >= 0.1:
            j += 1
        if j < i and t - seq[j][0] > 0:
            out.append((t, math.hypot(x - seq[j][1], y - seq[j][2]) / (t - seq[j][0])))
    return out


def stopped_time(speed, t0, t1):
    """[t0, t1]에서 속도 표본이 STOP_V 밑인 시간. 표본 i의 값은 다음 표본까지 이어진 것으로 본다.
    표본 사이 구간이 [t0, t1]과 하나도 겹치지 않으면 None(모름)."""
    total, seen = 0.0, False
    for (ta, v), (tb, _) in zip(speed, speed[1:]):
        lo, hi = max(ta, t0), min(tb, t1)
        if hi > lo:
            seen = True
            if v < STOP_V:
                total += hi - lo
    return total if seen else None


def zone_spans(track: Track, path, t0=-math.inf, t1=math.inf):
    """운반 로봇 중심이 path에서 CONFLICT_M 안에 들어온 [닿음, 떠남] 구간들(떠남은 CONFLICT_M + EXIT_MARGIN_M 밖).
    끝까지 안 떠나면 떠남은 None."""
    spans, start = [], None
    for t, x, y, _ in track.between(t0, t1):
        d = path_gap((x, y), path)
        if start is None and d <= CONFLICT_M:
            start = t
        elif start is not None and d > CONFLICT_M + EXIT_MARGIN_M:
            spans.append((start, t))
            start = None
    if start is not None:
        spans.append((start, None))
    return spans


OBSERVED_S = 1.0  # 사건 시작과 그 뒤 창 끝 둘레 이 안에 운반 로봇 표본이 있어야 겹침을 안다


def observed(track: Track, t, end) -> bool:
    """운반 로봇 참 자세가 사건 시작 t와 창 끝 min(t + HORIZON_S, end) 둘레 OBSERVED_S 안에 모두 있는가."""
    return (track.at(t, OBSERVED_S) is not None
            and track.at(min(t + HORIZON_S, end), OBSERVED_S) is not None)


def episode_span(track: Track, path, t):
    """사건 시작 t의 겹침 구간: t를 품거나 t 뒤 HORIZON_S 안에 시작하는 첫 구간. 없으면 None."""
    for enter, leave in zone_spans(track, path):
        if (leave is None or leave >= t) and enter <= t + HORIZON_S:
            return enter, leave
    return None


# ---- 사건 ----
def leg_of(detail):
    """CLEAN_SENT detail의 (다리 종류, 번호 또는 None, 목표)."""
    kind = detail.split(" ", 1)[0] if detail else ""
    m = WHAT.match(detail)
    target = detail.split(" to ", 1)[1].split(",", 1)[0] if " to " in detail else ""
    return kind, (int(m.group(2)) if m else None), target


def episodes_of(events):
    """청소 로봇 사건에서 비키기 사건들. 각 사건은 dict:
    start, start_i(기록 차례), resume(None이면 다시 가지 않음), kind(wait < yield < home 가운데 가장 센 것),
    transports(이름 댄 차례, 겹침 없이), first_detail, last_transport, opener(연 사건 코드), leg(시작 때 가던 다리
    (종류, 번호, 목표) 또는 None), leg_done(그 다리가 시작 전에 끝났는가)."""
    out, cur, leg, leg_done = [], None, None, True
    for i, (t, code, src, detail) in enumerate(events):
        if src != CLEANER:
            continue
        if code == "CLEAN_SENT":
            kind, k, target = leg_of(detail)
            if cur is not None and kind not in YIELD_LEGS:
                cur["resume"] = t
                cur["resume_detail"] = detail
                out.append(cur)
                cur = None
            if kind not in YIELD_LEGS:
                leg, leg_done = (kind, k, target), False
            continue
        if code in ("CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE", "CLEAN_LAP_DONE"):
            leg_done = True
        m = ROBOT.search(detail) if code in OPEN_CODES else None
        if m is None:
            continue
        name, kind = m.group(1), KIND_OF[code]
        if cur is None and out and out[-1]["resume"] is not None and t - out[-1]["resume"] <= MERGE_S:
            cur = out.pop()
            cur["resume"], cur["merged"] = None, cur["merged"] + 1
            cur.pop("resume_detail", None)
        if cur is None:
            cur = {"start": t, "start_i": i, "resume": None, "kind": kind, "transports": [name],
                   "opener": code, "first_detail": detail, "last_transport": name,
                   "leg": None if leg_done else leg, "merged": 0}
        else:
            if RANK[kind] > RANK[cur["kind"]]:
                cur["kind"] = kind
            if name not in cur["transports"]:
                cur["transports"].append(name)
            cur["last_transport"] = name
    if cur is not None:
        out.append(cur)
    return out


def planned_path(ep, cleaner: Track, lines, edges):
    """사건 시작 때 청소 로봇이 가려던 길 (점들, 이름). 정의는 모듈 설명."""
    pose = cleaner.at(ep["start"])
    here = (pose[1], pose[2]) if pose else None
    m = WHAT.match(ep["first_detail"])
    if ep["opener"] != "CLEAN_YIELD" and ep["opener"] != "CLEAN_HOME" and m:
        kind, k = m.group(1), int(m.group(2))
        if kind == "line" and k < len(lines):
            return [tuple(lines[k][0]), tuple(lines[k][1])], f"line {k}"
        if kind == "edge" and k < len(edges):
            return [tuple(p) for p in edges[k]], f"edge {k}"
    if here is None:
        return None, "none"
    leg = ep["leg"]
    if leg is not None and leg[0] in CLEAN_LEGS and leg[1] is not None and leg[1] < len(lines):
        a, b = lines[leg[1]][0], lines[leg[1]][1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = dx * dx + dy * dy
        s = 0.0 if n == 0 else max(0.0, min(1.0, ((here[0] - a[0]) * dx + (here[1] - a[1]) * dy) / n))
        foot = (a[0] + s * dx, a[1] + s * dy)
        if math.dist(foot, b) > 1e-6:
            return [foot, tuple(b)], f"rest of line {leg[1]}"
    if leg is not None and leg[0] == "edge" and leg[1] is not None and leg[1] < len(edges):
        pts = [tuple(p) for p in edges[leg[1]]]
        i = min(range(len(pts) - 1), key=lambda j: seg_point_gap(here, pts[j], pts[j + 1]))
        return [here, *pts[i + 1:]], f"rest of edge {leg[1]}"
    return [here], "spot"


def path_dir(path, cleaner: Track, t):
    if path is not None and len(path) >= 2 and math.dist(path[0], path[-1]) > 1e-6:
        return (path[-1][0] - path[0][0], path[-1][1] - path[0][1])
    pose = cleaner.at(t)
    return None if pose is None else (math.cos(pose[3]), math.sin(pose[3]))


def closest_time(track: Track, path, t0, t1):
    best = min(((path_gap((x, y), path), t) for t, x, y, _ in track.between(t0, t1)), default=None)
    return None if best is None else best[1]


def pair_gaps(a: Track, b: Track, t0=-math.inf, t1=math.inf, fp=None):
    """[(t, 몸 틈)]: a의 표본마다 SAMPLE_PAIR_S 안의 b 표본과. 중심 거리 − 2 × 발자국 반경이 PAIR_EXACT_M보다 크면
    그 값(실제보다 작은 값)을 적는다."""
    fp = fp or footprint()
    reach = max(math.hypot(x, y) for x, y in fp)
    out = []
    for t, x, y, yaw in a.between(t0, t1):
        q = b.at(t, SAMPLE_PAIR_S)
        if q is None:
            continue
        d = math.hypot(x - q[1], y - q[2])
        if d - 2 * reach > PAIR_EXACT_M:
            out.append((t, d - 2 * reach))
        else:
            out.append((t, poly_gap(body_poly(x, y, yaw, fp), body_poly(q[1], q[2], q[3], fp))))
    return out


def falls_below(gaps, limit) -> int:
    n, was = 0, False
    for _, g in gaps:
        now = g < limit
        n += now and not was
        was = now
    return n


def line_coverage(cleaner: Track, events, lines, t0, t1):
    """줄마다 참 자세 덮은 비율(정의는 모듈 설명)과 줄 길이. 청소 다리 동안의 자세가 하나도 없으면 (None, None)."""
    spans, start = [], None
    for t, code, src, detail in events:
        if src != CLEANER or code not in LEG_END_CODES:
            continue
        if start is not None:
            spans.append((start, t))
            start = None
        if code == "CLEAN_SENT" and leg_of(detail)[0] in CLEAN_LEGS:
            start = t
    if start is not None:
        spans.append((start, math.inf))
    pts = [(x, y) for s0, s1 in spans for t, x, y, _ in cleaner.between(max(s0, t0), min(s1, t1))]
    if not pts:
        return None, None
    arr = np.array(pts)
    cov, length = {}, {}
    for k, (a, b, *_) in enumerate(lines):
        span = math.dist(a, b)
        n = max(1, math.ceil(span / LINE_STEP_M))
        s = np.linspace(0.0, 1.0, n + 1)
        q = np.stack([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s], axis=1)
        near = np.zeros(len(q), dtype=bool)
        for chunk in range(0, len(arr), 4000):
            d = np.hypot(q[:, None, 0] - arr[None, chunk:chunk + 4000, 0],
                         q[:, None, 1] - arr[None, chunk:chunk + 4000, 1])
            near |= (d <= LINE_TOL_M).any(axis=1)
        cov[k] = float(near.mean())
        length[k] = span
    return cov, length


def weighted(cov, length, keys):
    keys = [k for k in keys if k in cov]
    total = sum(length[k] for k in keys)
    return None if total <= 0 else sum(cov[k] * length[k] for k in keys) / total


def _stat(values):
    v = [x for x in values if x is not None]
    if not v:
        return {"n": 0, "median": None, "mean": None, "max": None}
    return {"n": len(v), "median": statistics.median(v), "mean": statistics.fmean(v), "max": max(v)}


# ---- 사실 모으기(순수) ----
def facts_of(run, truth, events, pairs, lines, edges, solid=None, fp=None, end_why=None, memstop=False):
    """truth: {로봇: [(t, x, y, yaw)]}, events: [(t, code, source, detail)](기록 차례),
    pairs: pode3 참 자세의 (받은 시각, 시뮬 시각), lines: [(a, b, ...)], edges: [[점...]],
    solid: (x, y, yaw) -> 벽 · 진열대 몸 틈 함수(None이면 재지 않음), fp: 발자국(None이면 fleet_core),
    end_why: end_watch.jsonl 끝 까닭(없으면 None), memstop: 판 폴더에 MEMSTOP이 있다."""
    scene_name, cell, _ = scenes.parse_run(run)
    scene = scenes.SCENES[scene_name]
    tracks = {r: Track(truth.get(r, [])) for r in ROBOTS}
    cleaner = tracks[CLEANER]
    f = {"run": run, "scene": scene_name, "cell": cell, "rtf": rtf(pairs), "end_why": end_why,
         "memstop": memstop, "truth_missing": [r for r in ROBOTS if not tracks[r]]}
    c_ev = [e for e in events if e[2] == CLEANER]
    lap_start = next((t for t, c, _, _ in c_ev if c == "CLEAN_LAP_START"), None)
    lap_done_ev = next(((t, d) for t, c, _, d in c_ev if c == "CLEAN_LAP_DONE"), None)
    lap_done = lap_done_ev[0] if lap_done_ev else None
    end = max((s[0] for tr in tracks.values() for s in tr.seq), default=0.0)
    f["lap_start"], f["lap_done"] = lap_start, lap_done
    f["lap_time"] = None if lap_start is None or lap_done is None else lap_done - lap_start
    f["laps_end"] = next((t for t, c, _, _ in c_ev if c == "CLEAN_LAPS_END"), None)
    shipped = [t for t, c, _, _ in events if c == "ORDER_SHIPPED"]
    f["shipped"] = len(shipped)
    f["orders_done"] = max(shipped) if len(shipped) >= max(scene.shipped, 1) else None
    m = COVERED.search(lap_done_ev[1]) if lap_done_ev else None
    f["coverage_reported"] = float(m.group(1)) if m else None
    lap_end = lap_done if lap_done is not None else end
    sp = speeds(cleaner.seq)
    lap_stopped = stopped_time(sp, lap_start, lap_done) if lap_start is not None and f["lap_time"] else None
    f["stopped_ratio"] = None if lap_stopped is None else lap_stopped / f["lap_time"]
    # 참 자세 줄 덮음
    cov, length = (line_coverage(cleaner, events, lines, lap_start, lap_end) if lap_start is not None and cleaner
                   else (None, None))
    if cov is not None:
        f["line_coverage"] = {str(k): round(v, 4) for k, v in cov.items()}
        f["coverage_truth"] = weighted(cov, length, cov.keys())
        f["coverage_lower_aisle"] = weighted(cov, length, scenes.LOWER_AISLE)
        f["coverage_p3_lines"] = weighted(cov, length, scenes.P3_LINES)
    else:
        f["line_coverage"], f["coverage_truth"] = None, None
        f["coverage_lower_aisle"] = f["coverage_p3_lines"] = None
    # 서 있어야 하는 운반 로봇이 바퀴 동안 처음 자리에서 움직인 최대 거리(p3park)
    f["parked"] = scene.parked or None
    f["parked_moved_m"] = None
    if scene.parked and tracks[scene.parked] and lap_start is not None:
        seg = tracks[scene.parked].between(lap_start, lap_end)
        if seg:
            x0, y0 = seg[0][1], seg[0][2]
            f["parked_moved_m"] = max(math.hypot(x - x0, y - y0) for _, x, y, _ in seg)
    # 비키기 사건
    eps = []
    for ep in episodes_of(events):
        path, path_name = planned_path(ep, cleaner, lines, edges)
        first, last = ep["transports"][0], ep["last_transport"]
        row = {k: ep[k] for k in ("start", "resume", "kind", "transports", "opener", "first_detail",
                                  "merged")}
        row["path"] = path_name
        row["duration"] = None if ep["resume"] is None else ep["resume"] - ep["start"]
        stop_to = ep["resume"] if ep["resume"] is not None else lap_end
        row["stopped_s"] = stopped_time(sp, ep["start"], stop_to)
        # 가려던 길이나 운반 로봇 참 자세가 없으면 겹침을 모른다(겹침 없음이 아니다)
        row["conflict_known"] = bool(path) and observed(tracks[first], ep["start"], end)
        span = episode_span(tracks[first], path, ep["start"]) if row["conflict_known"] else None
        row["enter"] = None if span is None else span[0]
        row["lead"] = None if span is None else span[0] - ep["start"]
        span_last = (span if last == first else
                     episode_span(tracks[last], path, ep["start"])
                     if path and observed(tracks[last], ep["start"], end) else None)
        row["exit"] = None if span_last is None else span_last[1]
        row["resume_delay"] = (None if ep["resume"] is None or row["exit"] is None
                               else ep["resume"] - row["exit"])
        # 만남 꼴
        if path and tracks[first]:
            w0, w1 = ((span[0], span[1] if span[1] is not None else end) if span
                      else (ep["start"], ep["start"] + HORIZON_S))
            tc = closest_time(tracks[first], path, w0, w1)
            row["closest_t"] = tc
            row["class"] = (None if tc is None else
                            encounter_class(path_dir(path, cleaner, ep["start"]),
                                            tracks[first].heading(tc)))
        else:
            row["closest_t"], row["class"] = None, None
        gaps = pair_gaps(cleaner, tracks[first], ep["start"], stop_to, fp) if tracks[first] else []
        row["min_body_gap"] = min((g for _, g in gaps), default=None)
        eps.append(row)
    f["episodes"] = eps
    # 비키기 없는 스침
    passes = []
    for name in TRANSPORTS:
        tr = tracks[name]
        if not tr or not cleaner:
            continue
        windows = [(e["start"], e["resume"] if e["resume"] is not None else end) for e in eps]
        inside, cur = [], None
        for t, x, y, yaw in cleaner.seq:
            q = tr.at(t, SAMPLE_PAIR_S)
            near = (q is not None and math.hypot(x - q[1], y - q[2]) <= PASS_M
                    and not any(w0 <= t <= w1 for w0, w1 in windows))
            if near and cur is None:
                cur = [t, t]
            elif near:
                cur[1] = t
            elif cur is not None:
                inside.append(tuple(cur))
                cur = None
        if cur is not None:
            inside.append(tuple(cur))
        for a, b in inside:
            seg = [(math.hypot(x - q[1], y - q[2]), t, yaw) for t, x, y, yaw in cleaner.between(a, b)
                   if (q := tr.at(t, SAMPLE_PAIR_S)) is not None]
            dmin, tc, yaw = min(seg)
            gaps = pair_gaps(cleaner, tr, a, b, fp)
            passes.append({"transport": name, "start": a, "end": b, "closest_t": tc,
                           "min_center_m": dmin, "min_body_gap": min((g for _, g in gaps), default=None),
                           "class": encounter_class((math.cos(yaw), math.sin(yaw)), tr.heading(tc))})
    f["passes"] = sorted(passes, key=lambda p: p["start"])
    # 로봇 사이 몸 틈 · 접촉
    pair_min, pair_contacts = {}, {}
    for i, ra in enumerate(ROBOTS):
        for rb in ROBOTS[i + 1:]:
            key = f"{ra}-{rb}"
            if not tracks[ra] or not tracks[rb]:
                pair_min[key] = pair_contacts[key] = None
                continue
            gaps = pair_gaps(tracks[ra], tracks[rb], fp=fp)
            pair_min[key] = min((g for _, g in gaps), default=None)
            pair_contacts[key] = falls_below(gaps, CONTACT_M) if gaps else None  # 짝지은 표본이 없으면 모름
    f["pair_min_gap"], f["pair_contacts"] = pair_min, pair_contacts
    # 한 쌍이라도 모르면 판 최솟값도 모른다
    f["min_body_gap"] = None if None in pair_min.values() or not pair_min else min(pair_min.values())
    f["solid_contacts"] = {}
    if solid is not None:
        for r in ROBOTS:
            if tracks[r]:
                f["solid_contacts"][r] = falls_below([(t, solid(x, y, yaw)) for t, x, y, yaw in tracks[r].seq],
                                                     CONTACT_M)
    counts = [*pair_contacts.values(), *f["solid_contacts"].values()]
    f["contacts"] = None if (f["truth_missing"] or not counts or None in counts) else sum(counts)
    # 사건 요약
    f["episodes_by_kind"] = {k: sum(1 for e in eps if e["kind"] == k) for k in RANK}
    f["episodes_by_class"] = {}
    for e in eps:
        f["episodes_by_class"][str(e["class"])] = f["episodes_by_class"].get(str(e["class"]), 0) + 1
    f["passes_by_class"] = {}
    for p in f["passes"]:
        f["passes_by_class"][p["class"]] = f["passes_by_class"].get(p["class"], 0) + 1
    f["lead"] = _stat([e["lead"] for e in eps])
    f["resume_delay"] = _stat([e["resume_delay"] for e in eps])
    f["episodes_no_conflict"] = sum(1 for e in eps if e["conflict_known"] and e["enter"] is None)
    f["episodes_unknown"] = sum(1 for e in eps if not e["conflict_known"])
    f["episodes_no_resume"] = sum(1 for e in eps if e["resume"] is None)
    return f


def rtf(pairs):
    """(받은 시각, 시뮬 시각) 쌍의 시뮬 구간 / 받은 구간(12-05 analyze.py와 같음)."""
    if len(pairs) < 2:
        return None
    pairs = sorted(pairs)
    wall = pairs[-1][0] - pairs[0][0]
    return None if wall <= 0 else (pairs[-1][1] - pairs[0][1]) / wall


def end_record(run_dir: Path):
    """end_watch.jsonl(12-05 판은 board_mover.jsonl)의 마지막 끝 까닭. 없으면 None."""
    watch = next((p for p in (run_dir / "end_watch.jsonl", run_dir / "board_mover.jsonl") if p.exists()), None)
    if watch is None:
        return None
    ends = []
    for x in watch.read_text(encoding="utf-8").splitlines():
        try:
            r = json.loads(x)
        except json.JSONDecodeError:
            continue  # 끊긴 판의 덜 쓴 줄
        if isinstance(r, dict) and r.get("ev") == "end":
            ends.append(r)
    return ends[-1].get("why") if ends else None


def pre_discard(run_dir: Path):
    """bag을 열기 전에 알 수 있는 버릴 까닭(판이 제대로 끝나지 않음, MEMSTOP). 덜 쓴 bag을 열다 멈추지 않게 먼저 본다."""
    return discard({"rtf": RTF_MIN, "end_why": end_record(run_dir), "memstop": (run_dir / "MEMSTOP").exists()})


def discard(f):
    """버릴 까닭: 실시간 비 < RTF_MIN 또는 모름, 판이 제대로 끝나지 않음(end_watch 끝 까닭이 laps_end · limit이
    아님: launch가 먼저 죽음 · 끊김), 메모리 부족 멈춤(MEMSTOP). 시뮬 900 s에 못 끝낸 판(limit)은 결과라 버리지 않는다."""
    why = []
    if f["rtf"] is None or f["rtf"] < RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {RTF_MIN}")
    if f.get("end_why") not in ("laps_end", "limit"):
        why.append(f"run did not end normally (end_watch: {f.get('end_why')})")
    if f.get("memstop"):
        why.append("stopped for low memory (MEMSTOP)")
    return why


# ---- 요약 ----
COLUMNS = ("run", "rtf", "lap_time", "shipped", "orders_done", "n_wait", "n_yield", "n_home", "no_conflict",
           "lead_med", "resume_delay_med", "stopped_ratio", "coverage_reported", "coverage_truth",
           "coverage_lower_aisle", "coverage_p3_lines", "min_body_gap_mm", "contacts", "passes")


def row_of(f):
    def r(v, n=3):
        return None if v is None else round(v, n)
    k = f["episodes_by_kind"]
    return {"run": f["run"], "rtf": r(f["rtf"], 4), "lap_time": r(f["lap_time"], 1), "shipped": f["shipped"],
            "orders_done": r(f["orders_done"], 1), "n_wait": k["wait"], "n_yield": k["yield"],
            "n_home": k["home"], "no_conflict": f["episodes_no_conflict"],
            "lead_med": r(f["lead"]["median"], 1), "resume_delay_med": r(f["resume_delay"]["median"], 1),
            "stopped_ratio": r(f["stopped_ratio"]), "coverage_reported": f["coverage_reported"],
            "coverage_truth": r(f["coverage_truth"]), "coverage_lower_aisle": r(f["coverage_lower_aisle"]),
            "coverage_p3_lines": r(f["coverage_p3_lines"]),
            "min_body_gap_mm": None if f["min_body_gap"] is None else round(f["min_body_gap"] * 1000, 1),
            "contacts": f["contacts"], "passes": len(f["passes"])}


def summary_md(facts, discarded=()):
    """판마다 한 줄 표와, 버리지 않은 판을 모은 칸 요약(사건 지표는 모든 사건을 모은 중앙값 · 평균)."""
    rows = [row_of(f) for f in facts]
    out = ["| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    out += ["| " + " | ".join("-" if r[c] is None else str(r[c]) for c in COLUMNS) + " |" for r in rows]
    if discarded:
        out += ["", "버린 판: " + ", ".join(f"{n} ({'; '.join(w)})" for n, w in discarded)]
    groups = {}
    for f in facts:
        groups.setdefault((f["scene"], f["cell"]), []).append(f)
    out += ["", "| 장면 | 칸 | 판 | 사건 | 앞섬 중앙값 s | 앞섬 평균 s | 다시 감 늦음 중앙값 s | 다시 감 늦음 평균 s |"
            " 정지 비율 평균 | 덮음(참) 평균 | 아래 통로 평균 | P-3 줄 평균 | 바퀴 s 평균 | 최소 몸 틈 mm | 접촉 합 |",
            "|" + "---|" * 15]

    def mean(vs):
        vs = [v for v in vs if v is not None]
        return "-" if not vs else f"{statistics.fmean(vs):.3f}"

    def med(vs):
        vs = [v for v in vs if v is not None]
        return "-" if not vs else f"{statistics.median(vs):.1f}"
    for (scene, cell), fs in sorted(groups.items()):
        eps = [e for f in fs for e in f["episodes"]]
        gaps = [f["min_body_gap"] for f in fs if f["min_body_gap"] is not None]
        contacts = [f["contacts"] for f in fs]
        out.append(" | ".join([
            f"| {scene}", cell, str(len(fs)), str(len(eps)), med([e["lead"] for e in eps]),
            mean([e["lead"] for e in eps]), med([e["resume_delay"] for e in eps]),
            mean([e["resume_delay"] for e in eps]), mean([f["stopped_ratio"] for f in fs]),
            mean([f["coverage_truth"] for f in fs]), mean([f["coverage_lower_aisle"] for f in fs]),
            mean([f["coverage_p3_lines"] for f in fs]), mean([f["lap_time"] for f in fs]),
            "-" if not gaps else f"{min(gaps) * 1000:.1f}",
            "-" if any(c is None for c in contacts) else str(sum(contacts))]) + " |")
    return "\n".join(out) + "\n"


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


def solid_gap_fn():
    """바깥 벽과 시뮬 진열대에 대한 몸 틈(겹치면 0). 중심이 NEAR_SOLID_M 밖이면 중심 틈 − 발자국 반경."""
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    x0, y0, x1, y1 = site.bounds()
    shelves = [tuple(r) for r in (getattr(site, "sim_shelves", None) or ())]
    fp = footprint()
    reach = max(math.hypot(x, y) for x, y in fp)
    rects = [[(a, b), (c, b), (c, d), (a, d)] for a, b, c, d in shelves]

    def rect_center_gap(x, y, r):
        a, b, c, d = r
        return math.hypot(max(a - x, 0.0, x - c), max(b - y, 0.0, y - d))

    def gap(x, y, yaw):
        wall = min(x - x0, x1 - x, y - y0, y1 - y)
        near = [(r, rp) for r, rp in zip(shelves, rects) if rect_center_gap(x, y, r) <= NEAR_SOLID_M]
        far = [rect_center_gap(x, y, r) - reach for r in shelves if rect_center_gap(x, y, r) > NEAR_SOLID_M]
        if wall > NEAR_SOLID_M and not near:
            return min([wall - reach, *far])
        poly = body_poly(x, y, yaw, fp)
        g = (min(min(p[0] for p in poly) - x0, x1 - max(p[0] for p in poly),
                 min(p[1] for p in poly) - y0, y1 - max(p[1] for p in poly))
             if wall <= NEAR_SOLID_M else wall - reach)
        for _, rp in near:
            g = min(g, poly_gap(poly, rp))
        return max(min([g, *far]), 0.0)
    return gap


def load(run_dir: Path) -> dict:
    from fleet_core import coverage
    from fleet_core.fleet_map import load_fleet_map
    topics = ["/central/events", *[f"/{r}/sim/truth" for r in ROBOTS]]
    bag = read_bag(run_dir / "bag", topics)
    pairs = [(t, _stamp(m.header.stamp)) for t, m in bag[f"/{CLEANER}/sim/truth"]]
    truth = {r: [(_stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                  _yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]] for r in ROBOTS}
    clock = SimClock(pairs)
    events = [(_stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    plan = coverage.make_plan(load_fleet_map("v7"))
    return facts_of(run_dir.name, truth, events, pairs, plan.lines, plan.edges, solid=solid_gap_fn(),
                    end_why=end_record(run_dir), memstop=(run_dir / "MEMSTOP").exists())


class SimClock:
    """bag 받은 시각 -> 시뮬 시각(12-05 analyze.py와 같음)."""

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


def _json_default(v):
    return None if isinstance(v, float) and not math.isfinite(v) else str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--summary", type=Path)
    ap.add_argument("--csv", type=Path)
    ap.add_argument("--check", action="store_true", help="버릴 판이면 끝 코드 3")
    a = ap.parse_args()
    kept, gone, rows = [], [], []
    for run in a.runs:
        if a.check and (why := pre_discard(run)):
            print(json.dumps({"run": run.name, "rtf": None, "discard": why}, ensure_ascii=False))
            sys.exit(3)
        f = load(run)
        why = discard(f)
        if a.check:
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "discard": why}, ensure_ascii=False))
            sys.exit(3 if why else 0)
        rows.append({"facts": f, "discard": why})
        (gone.append((run.name, why)) if why else kept.append(f))
        print(json.dumps({"run": run.name, "discard": why, **row_of(f)}, ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False, default=_json_default) + "\n"
                                  for r in rows), encoding="utf-8")
    if a.summary:
        a.summary.write_text(summary_md(kept, gone), encoding="utf-8")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=[*COLUMNS, "discard"])
            w.writeheader()
            for r in rows:
                w.writerow({**row_of(r["facts"]), "discard": "; ".join(r["discard"])})


if __name__ == "__main__":
    main()
