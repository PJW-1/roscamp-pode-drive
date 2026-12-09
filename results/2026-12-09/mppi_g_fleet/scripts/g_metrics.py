#!/usr/bin/env python3
"""운반 로봇 MPPI G 칸 Gazebo 판 지표(2026-12-09). 판 폴더의 bag(mcap)을 읽는다.

    python3 g_metrics.py <판 폴더>... [--json out.jsonl] [--summary out.md] [--csv out.csv]
    python3 g_metrics.py --check <판 폴더>   # 끝 코드 0 유효, 3 버릴 판, 4 g 칸 판에 접촉, 5 설정 오류, 6 g 칸 멈춤, 그 밖 분석 오류

출처: a1207/g9b(681b6a04) results/2026-12-06/cleaner_yield_gz/scripts/yield_metrics.py에서 기하 함수
(seg_point_gap ~ poly_gap, body_poly, Track, pair_gaps, falls_below, solid_gap_fn, line_coverage, rtf, SimClock,
read_bag, end_record)를 그대로 가져왔다. 비키기 사건 지표는 뺐고, 벽 · 진열대 기하는 장면 배치(v7, d2)에서 읽고,
멈춤 지표와 launch.log 세기를 더했다.

시각은 모두 시뮬 시각이다. 위치는 Gazebo 참 자세(/podeN/sim/truth), 상태는 /podeN/state(RobotState.stamp),
사건은 /central/events다.
- 접촉: 로봇 쌍 몸 틈(발자국 fleet_core.coverage.FOOTPRINT 다각형 사이 거리)이 CONTACT_M 밑으로 내려간 횟수와,
  로봇마다 벽 · 진열대(load_fleet_map(<배치>)의 bounds와 sim_shelves) 몸 틈이 CONTACT_M 밑으로 내려간 횟수의 합.
  참 자세가 없는 로봇이 있거나 짝지은 표본이 없는 쌍이 있으면 None(그래도 확인한 접촉이 있으면 그 수).
  멈춤 구간에는 상태가 바뀐 시각의 참 자세를 넣지 않는다.
- min_body_gap: 로봇 쌍 몸 틈의 판 최솟값(m). 한 쌍이라도 모르면 None. 벽 · 진열대 최소 틈은 적기만 한다.
- 10 s 멈춤(stalls_10s): 운반 로봇의 state가 MOVING · BLOCKED · RECOVERING인 구간(그 표본부터 셋이 아닌 다음 표본까지) 안에서,
  고정점(구간 첫 참 자세, 벗어나면 벗어난 자세)에서 STILL_M 안에 계속 머문 연속 구간이 STALL_S 이상이면 하나.
  구간 길이 = 고정점 시각부터 STILL_M 안의 마지막 참 자세 시각까지. 운반 로봇의 state나 참 자세가 없으면 None.
  그 가운데 state가 BLOCKED · RECOVERING인 구간만의 10 s 이상 머묾도 따로 센다(blocked_10s, 적기만).
- 청소 로봇 지표(바퀴 시간, 덮음)는 청소 로봇이 있는 장면(fleet8)에서만 적는다.
- launch.log: 운반 로봇마다 "FollowPathMPPI_G"가 든 줄 수와 "delay_comp_settle"가 든 줄 수(그 로봇 이름이 든 줄).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from bisect import bisect_left, bisect_right
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes  # noqa: E402

CONTACT_M = 0.005  # yield_metrics와 같음
SAMPLE_PAIR_S = 0.05
PAIR_EXACT_M = 0.30  # 중심 거리 − 발자국 반경 둘이 이 안이면 다각형으로 정확히 잰다
NEAR_SOLID_M = 0.12  # 중심이 벽 · 진열대에서 이 안일 때만 몸 틈을 정확히 잰다
RTF_MIN = 0.98
STALL_S = 10.0  # 멈춤 길이 문턱(고정)
STILL_M = 0.05  # 머묾 반경(고정)
MOVING = ("MOVING",)
BLOCKED = ("BLOCKED", "RECOVERING")
STALL_STATES = MOVING + BLOCKED  # 기준 4절 J4: 이 상태들이 이어지는 동안 머문 10 s가 멈춤(WAITING · IDLE 등은 뺌)
LINE_TOL_M = 0.03
LINE_STEP_M = 0.01
CLEAN_LEGS = ("line", "detour")
LEG_END_CODES = ("CLEAN_SENT", "CLEAN_LINE_DONE", "CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LAP_DONE",
                 "CLEAN_EDGE_LEG_DONE", "CLEAN_LINE_DEFERRED", "CLEAN_OBSTACLE", "CLEAN_NO_PROGRESS")
COVERED = re.compile(r", covered ([\d.]+) of the clean grid")
LOG_KEYS = ("FollowPathMPPI_G", "delay_comp_settle", "timing FollowPathMPPI_G")
G_RAN_KEY = "timing FollowPathMPPI_G"  # TimingShim 요약(10 s마다 warn): G가 실제로 계산했다는 표


# ---- 기하(yield_metrics 그대로) ----
def seg_point_gap(p, a, b) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    s = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
    return math.hypot(p[0] - ax - s * dx, p[1] - ay - s * dy)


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


def pair_gaps(a: Track, b: Track, fp=None):
    """[(t, 몸 틈)]: a의 표본마다 SAMPLE_PAIR_S 안의 b 표본과. 중심 거리 − 2 × 발자국 반경이 PAIR_EXACT_M보다 크면
    그 값(실제보다 작은 값)을 적는다."""
    fp = fp or footprint()
    reach = max(math.hypot(x, y) for x, y in fp)
    out = []
    for t, x, y, yaw in a.seq:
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


def solid_gap_fn(layout: str, fp=None):
    """배치의 바깥 벽(bounds)과 시뮬 진열대(sim_shelves, 없으면 shelves)에 대한 몸 틈(겹치면 0).
    중심이 NEAR_SOLID_M 밖이면 중심 틈 − 발자국 반경."""
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map(layout)
    x0, y0, x1, y1 = site.bounds()
    shelves = [tuple(r) for r in (getattr(site, "sim_shelves", None) or ())]
    fp = fp or footprint()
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


def leg_of(detail):
    return detail.split(" ", 1)[0] if detail else ""


def line_coverage(cleaner: Track, cleaner_name, events, lines, t0, t1):
    """줄마다 참 자세 덮은 비율과 줄 길이(yield_metrics와 같은 정의). 청소 다리 동안 자세가 없으면 (None, None)."""
    import numpy as np
    spans, start = [], None
    for t, code, src, detail in events:
        if src != cleaner_name or code not in LEG_END_CODES:
            continue
        if start is not None:
            spans.append((start, t))
            start = None
        if code == "CLEAN_SENT" and leg_of(detail) in CLEAN_LEGS:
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


# ---- 멈춤 ----
def state_spans(states, want, end):
    """states [(t, state, goal)](시각 순)에서 state가 want 안인 연속 구간 [(t0, t1, 닫힘)].
    표본의 값은 다음 표본까지 이어지고(닫힘 True, t1은 바뀐 시각), 마지막 표본은 end까지 이어진다(닫힘 False)."""
    out, start = [], None
    for t, s, _ in states:
        if s in want and start is None:
            start = t
        elif s not in want and start is not None:
            out.append((start, t, True))
            start = None
    if start is not None:
        out.append((start, max(end, start), False))
    return out


def still_spans(track: Track, t0, t1, closed=False):
    """[t0, t1](closed면 [t0, t1)) 안의 참 자세를 고정점에서 STILL_M 안에 머문 연속 구간 [(시작, 끝, x, y)]으로 나눈다.
    고정점은 구간 첫 자세이고, STILL_M을 벗어난 자세가 다음 고정점이다. 끝은 STILL_M 안의 마지막 자세 시각."""
    out, anchor, last = [], None, None
    for t, x, y, _ in track.between(t0, t1):
        if closed and t >= t1:
            break
        if anchor is not None and math.hypot(x - anchor[1], y - anchor[2]) <= STILL_M:
            last = t
            continue
        if anchor is not None:
            out.append((anchor[0], last, anchor[1], anchor[2]))
        anchor, last = (t, x, y), t
    if anchor is not None:
        out.append((anchor[0], last, anchor[1], anchor[2]))
    return out


def stalls_of(robot, states, track: Track, want, end):
    """state가 want인 구간 안에서 STALL_S 이상 머문 구간들(정의는 모듈 설명)."""
    ts = [s[0] for s in states]
    out = []
    for a, b, closed in state_spans(states, want, end):
        # 다음 상태로 바뀐 시각의 자세는 넣지 않는다(기록 끝까지 열린 구간은 끝 자세까지 넣는다)
        for s, e, x, y in still_spans(track, a, b, closed):
            if e - s >= STALL_S:
                i = bisect_right(ts, s) - 1
                goals = []
                for _, st, g in states[max(i, 0):bisect_right(ts, e)]:
                    if st in want and g not in goals:
                        goals.append(g)
                out.append({"robot": robot, "start": round(s, 2), "end": round(e, 2),
                            "length": round(e - s, 2), "x": round(x, 3), "y": round(y, 3),
                            "goal": goals[0] if goals else "", "goals": goals})
    return out


# ---- 사실 모으기(순수) ----
def run_id(name: str) -> tuple[str, str]:
    """판 폴더 이름 <장면>_<칸>_<번호> -> (장면, 칸). 칸은 CELLS 밖이어도 된다(12-07 보정 판)."""
    parts = name.split("_")
    if len(parts) != 3 or parts[0] not in scenes.SCENES or not parts[2].isdigit():
        raise KeyError(name)
    return parts[0], parts[1]


def facts_of(run, truth, states, events, pairs, solid=None, fp=None, lines=None, end_why=None,
             memstop=False, log_counts=None, meta=None):
    """truth: {로봇: [(t, x, y, yaw)]}, states: {로봇: [(t, state, current_goal)]},
    events: [(t, code, source, detail)], pairs: 첫 로봇 참 자세의 (받은 시각, 시뮬 시각),
    solid: (x, y, yaw) -> 벽 · 진열대 몸 틈(None이면 재지 않음, 그러면 contacts도 None),
    lines: 청소 줄 [(a, b, ...)](청소 장면만), log_counts: launch.log 세기, meta: run_meta에서 읽은 값."""
    scene_name, cell = run_id(run)
    scene = scenes.SCENES[scene_name]
    robots = scene.robots
    tracks = {r: Track(truth.get(r, [])) for r in robots}
    f = {"run": run, "scene": scene_name, "cell": cell, "rtf": rtf(pairs), "end_why": end_why,
         "memstop": memstop, "truth_missing": [r for r in robots if not tracks[r]], **(meta or {})}
    end = max((s[0] for tr in tracks.values() for s in tr.seq), default=0.0)
    shipped = [t for t, c, _, _ in events if c == "ORDER_SHIPPED"]
    f["shipped"] = len(shipped)
    f["ship_end_t"] = max(shipped) if shipped else None
    # 로봇 쌍 몸 틈 · 접촉
    pair_min, pair_contacts = {}, {}
    for i, ra in enumerate(robots):
        for rb in robots[i + 1:]:
            key = f"{ra}-{rb}"
            if not tracks[ra] or not tracks[rb]:
                pair_min[key] = pair_contacts[key] = None
                continue
            gaps = pair_gaps(tracks[ra], tracks[rb], fp=fp)
            pair_min[key] = min((g for _, g in gaps), default=None)
            pair_contacts[key] = falls_below(gaps, CONTACT_M) if gaps else None
    f["pair_min_gap"], f["pair_contacts"] = pair_min, pair_contacts
    f["min_body_gap"] = None if not pair_min or None in pair_min.values() else min(pair_min.values())
    f["solid_contacts"], f["solid_min_gap"] = {}, {}
    if solid is not None:
        for r in robots:
            if tracks[r]:
                g = [(t, solid(x, y, yaw)) for t, x, y, yaw in tracks[r].seq]
                f["solid_contacts"][r] = falls_below(g, CONTACT_M)
                f["solid_min_gap"][r] = min(v for _, v in g)
    counts = [*pair_contacts.values(), *f["solid_contacts"].values()]
    # 확인한 접촉이 있으면 모르는 쌍이 있어도 그 수를 적는다(조기 종료 · J1 불합격). 없을 때만 모르면 None
    known = sum(c for c in counts if c is not None)
    unknown = solid is None or bool(f["truth_missing"]) or not counts or None in counts
    f["contacts"] = known if known > 0 else (None if unknown else 0)
    # 운반 로봇 멈춤
    stalls, blocked, known = [], [], True
    for r in scene.transports:
        st = sorted(states.get(r, []))
        if not st or not tracks[r]:
            known = False
            continue
        stalls += stalls_of(r, st, tracks[r], STALL_STATES, end)
        blocked += stalls_of(r, st, tracks[r], BLOCKED, end)
    f["stalls_10s"] = len(stalls) if known else None
    f["stalls"] = sorted(stalls, key=lambda s: s["start"])
    f["blocked_10s"] = len(blocked) if known else None
    f["blocked"] = sorted(blocked, key=lambda s: s["start"])
    # 청소 로봇(청소 장면만, 적기만)
    if scene.cleaner:
        c_ev = [e for e in events if e[2] == scene.cleaner]
        lap_start = next((t for t, c, _, _ in c_ev if c == "CLEAN_LAP_START"), None)
        lap_done_ev = next(((t, d) for t, c, _, d in c_ev if c == "CLEAN_LAP_DONE"), None)
        lap_done = lap_done_ev[0] if lap_done_ev else None
        f["lap_time"] = None if lap_start is None or lap_done is None else lap_done - lap_start
        m = COVERED.search(lap_done_ev[1]) if lap_done_ev else None
        f["coverage_reported"] = float(m.group(1)) if m else None
        cleaner = tracks[scene.cleaner]
        cov, length = ((line_coverage(cleaner, scene.cleaner, events, lines, lap_start,
                                      lap_done if lap_done is not None else end))
                       if lines and lap_start is not None and cleaner else (None, None))
        total = sum(length.values()) if length else 0.0
        f["coverage_truth"] = None if not cov or total <= 0 else sum(cov[k] * length[k] for k in cov) / total
    f["mppi_log"] = log_counts
    return f


def rtf(pairs):
    """(받은 시각, 시뮬 시각) 쌍의 시뮬 구간 / 받은 구간."""
    if len(pairs) < 2:
        return None
    pairs = sorted(pairs)
    wall = pairs[-1][0] - pairs[0][0]
    return None if wall <= 0 else (pairs[-1][1] - pairs[0][1]) / wall


def count_log(text: str, robots) -> dict:
    """launch.log에서 로봇마다 LOG_KEYS가 든 줄 수(그 로봇 이름이 /podeN/ 또는 podeN. 꼴로 든 줄)."""
    out = {r: {k: 0 for k in LOG_KEYS} for r in robots}
    pats = {r: re.compile(rf"(/{r}/|\b{r}\.)") for r in robots}
    for line in text.splitlines():
        keys = [k for k in LOG_KEYS if k in line]
        if not keys:
            continue
        for r in robots:
            if pats[r].search(line):
                for k in keys:
                    out[r][k] += 1
    return out


def read_meta(run_dir: Path) -> dict:
    """run_meta.txt 첫 줄의 code= · build= 값(없으면 None)과 param 줄(로봇마다 controller_plugins, G settle)."""
    p = run_dir / "run_meta.txt"
    text = p.read_text(encoding="utf-8", errors="replace") if p.exists() else ""
    first = text.splitlines()[0] if text else ""
    out = {}
    for k in ("code", "build"):
        m = re.search(rf"\b{k}=(\S+)", first)
        out[k] = m.group(1) if m else None
    # 판 시작 약 60 s 뒤 run_g.sh param_report가 적은 줄(기준 3절 G 설정 확인)
    out["param_plugins"], out["param_settle"] = {}, {}
    for line in text.splitlines():
        m = re.match(r"param (\S+) (controller_plugins|FollowPathMPPI_G\.delay_comp_settle_enabled): (.*)$", line)
        if m:
            key = "param_plugins" if m.group(2) == "controller_plugins" else "param_settle"
            out[key][m.group(1)] = m.group(3).strip()
    return out


def end_record(run_dir: Path):
    """end_watch.jsonl의 마지막 끝 까닭. 없으면 None."""
    watch = run_dir / "end_watch.jsonl"
    if not watch.exists():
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


def discard(f):
    """버릴 까닭: 실시간 비 < RTF_MIN 또는 모름, 정상 끝(scenes.NORMAL_ENDS)이 아님, MEMSTOP."""
    why = []
    if f["rtf"] is None or f["rtf"] < RTF_MIN:
        why.append(f"real-time factor {f['rtf']} < {RTF_MIN}")
    if f.get("end_why") not in scenes.NORMAL_ENDS:
        why.append(f"run did not end normally (end_watch: {f.get('end_why')})")
    if f.get("memstop"):
        why.append("stopped for low memory (MEMSTOP)")
    return why


def pre_discard(run_dir: Path):
    """bag을 열기 전에 알 수 있는 버릴 까닭."""
    return discard({"rtf": RTF_MIN, "end_why": end_record(run_dir), "memstop": (run_dir / "MEMSTOP").exists()})


def _plugins_ok(text, want_g: bool) -> bool:
    """ros2 param get controller_plugins 출력: 조회가 됐고, G가 있어야(want_g) 또는 없어야 한다."""
    if not text or "String values are:" not in text:
        return False
    return ("'FollowPathMPPI_G'" in text) == want_g


def g_setup_ok(f) -> bool:
    """기준 3절: g 칸은 운반 로봇마다 G 요약 줄 · controller_plugins의 G · settle true가 있어야 하고,
    rpp 칸은 G가 든 줄이 없고 로봇마다 controller_plugins에 G가 없어야 한다(운반 로봇은 조회가 돼야 한다)."""
    log = f.get("mppi_log")
    if not log:
        return False
    plugins, settle = f.get("param_plugins") or {}, f.get("param_settle") or {}
    transports = list(log)
    if f["cell"] == "g":
        return (all(c.get(G_RAN_KEY, 0) > 0 for c in log.values())
                and all(_plugins_ok(plugins.get(r), True) for r in transports)
                and all("Boolean value is: True" in (settle.get(r) or "") for r in transports))
    return (all(c.get("FollowPathMPPI_G", 0) == 0 for c in log.values())
            and all(r in plugins for r in transports)
            and all(_plugins_ok(text, False) for text in plugins.values()))


def check_code(f) -> int:
    """--check 끝 코드(이 차례로): 5 설정 오류(G 안 돎 · rpp에 G, 버릴 판이어도), 4 g 칸 판에 접촉(버릴 판이어도, 조기 종료),
    3 버릴 판,
    6 유효한 g 칸 판에 10 s 멈춤(실행기가 두 판째에 멈춘다), 0 그 밖."""
    if not g_setup_ok(f):
        return 5
    if f["cell"] == "g" and f["contacts"]:
        return 4
    if discard(f):
        return 3
    if f["cell"] == "g" and f.get("stalls_10s"):
        return 6
    return 0


# ---- 요약 ----
COLUMNS = ("run", "rtf", "end_why", "shipped", "ship_end_t", "contacts", "min_body_gap_mm", "stalls_10s",
           "blocked_10s", "coverage_reported", "mppi_g_lines", "settle_lines")


def row_of(f):
    def r(v, n=3):
        return None if v is None else round(v, n)
    log = f.get("mppi_log") or {}
    return {"run": f["run"], "rtf": r(f["rtf"], 4), "end_why": f["end_why"], "shipped": f["shipped"],
            "ship_end_t": r(f["ship_end_t"], 1), "contacts": f["contacts"],
            "min_body_gap_mm": None if f["min_body_gap"] is None else round(f["min_body_gap"] * 1000, 1),
            "stalls_10s": f["stalls_10s"], "blocked_10s": f["blocked_10s"],
            "coverage_reported": f.get("coverage_reported"),
            "mppi_g_lines": " ".join(f"{k}:{v['FollowPathMPPI_G']}" for k, v in log.items()) or None,
            "settle_lines": " ".join(f"{k}:{v['delay_comp_settle']}" for k, v in log.items()) or None}


def group_row(fs):
    """장면 · 칸 하나의 요약 값. 모르는 판이 하나라도 있으면 그 칸 값은 None."""
    def known(key):
        v = [f[key] for f in fs]
        return None if any(x is None for x in v) else v
    c, g, s, rt = known("contacts"), known("min_body_gap"), known("stalls_10s"), known("rtf")
    return {"runs": len(fs), "contacts": None if c is None else sum(c),
            "min_body_gap": None if g is None or not g else min(g),
            "shipped_mean": statistics.fmean(f["shipped"] for f in fs) if fs else None,
            "stalls_10s": None if s is None else sum(s), "rtf_min": None if rt is None or not rt else min(rt)}


def summary_md(facts, discarded=()):
    rows = [row_of(f) for f in facts]
    out = ["| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    out += ["| " + " | ".join("-" if r[c] is None else str(r[c]) for c in COLUMNS) + " |" for r in rows]
    if discarded:
        out += ["", "버린 판: " + ", ".join(f"{n} ({'; '.join(w)})" for n, w in discarded)]
    stalls = [s for f in facts for s in f["stalls"]]
    if stalls:
        out += ["", "| 판 | 로봇 | 시작 s | 끝 s | 길이 s | x | y | goal |", "|" + "---|" * 8]
        out += [f"| {f['run']} | {s['robot']} | {s['start']} | {s['end']} | {s['length']} | {s['x']} | {s['y']} |"
                f" {','.join(s['goals'])} |" for f in facts for s in f["stalls"]]
    groups = {}
    for f in facts:
        groups.setdefault((f["scene"], f["cell"]), []).append(f)
    out += ["", "| 장면 | 칸 | 판 | 접촉 합 | 최소 몸 틈 mm | 출고 평균 | 10 s 멈춤 합 | 실시간 비 최솟값 |",
            "|" + "---|" * 8]
    for (scene, cell), fs in sorted(groups.items()):
        g = group_row(fs)
        out.append(" | ".join([
            f"| {scene}", cell, str(g["runs"]), "-" if g["contacts"] is None else str(g["contacts"]),
            "-" if g["min_body_gap"] is None else f"{g['min_body_gap'] * 1000:.1f}",
            f"{g['shipped_mean']:.2f}", "-" if g["stalls_10s"] is None else str(g["stalls_10s"]),
            "-" if g["rtf_min"] is None else f"{g['rtf_min']:.4f}"]) + " |")
    return "\n".join(out) + "\n"


# ---- 판 폴더 읽기 ----
class BagUnreadable(Exception):
    """판 bag을 열거나 읽지 못함(분석 코드의 오류와 가른다)."""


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


class SimClock:
    """bag 받은 시각 -> 시뮬 시각."""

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


def load(run_dir: Path) -> dict:
    scene_name, _ = run_id(run_dir.name)
    scene = scenes.SCENES[scene_name]
    robots = scene.robots
    topics = ["/central/events", *[f"/{r}/sim/truth" for r in robots], *[f"/{r}/state" for r in robots]]
    try:
        bag = read_bag(run_dir / "bag", topics)
    except Exception as e:
        raise BagUnreadable(f"{run_dir / 'bag'}: {e}") from e
    pairs = [(t, _stamp(m.header.stamp)) for t, m in bag[f"/{robots[0]}/sim/truth"]]
    truth = {r: [(_stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                  _yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]] for r in robots}
    clock = SimClock(pairs)
    events = [(_stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    # RobotState.stamp는 시뮬 시각, 켜질 때 0이면 받은 시각으로 바꾼다
    states = {r: [(_stamp(m.stamp) or clock(t), m.state, m.current_goal) for t, m in bag[f"/{r}/state"]]
              for r in robots}
    lines = None
    if scene.cleaner:
        from fleet_core import coverage
        from fleet_core.fleet_map import load_fleet_map
        lines = coverage.make_plan(load_fleet_map(scene.layout)).lines
    log = run_dir / "launch.log"
    log_counts = (count_log(log.read_text(encoding="utf-8", errors="replace"), scene.transports)
                  if log.exists() else None)
    return facts_of(run_dir.name, truth, states, events, pairs, solid=solid_gap_fn(scene.layout), lines=lines,
                    end_why=end_record(run_dir), memstop=(run_dir / "MEMSTOP").exists(),
                    log_counts=log_counts, meta=read_meta(run_dir))


def setup_facts(run_dir: Path) -> dict:
    """bag 없이 G 설정 확인(g_setup_ok)에 쓰는 값: 칸, launch.log 세기, run_meta."""
    scene_name, cell = run_id(run_dir.name)
    log = run_dir / "launch.log"
    counts = (count_log(log.read_text(encoding="utf-8", errors="replace"), scenes.SCENES[scene_name].transports)
              if log.exists() else None)
    return {"cell": cell, "mppi_log": counts, **read_meta(run_dir)}


def _json_default(v):
    return None if isinstance(v, float) and not math.isfinite(v) else str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--summary", type=Path)
    ap.add_argument("--csv", type=Path)
    ap.add_argument("--check", action="store_true", help="끝 코드 3 버릴 판, 4 g 칸 접촉")
    a = ap.parse_args()
    kept, gone, rows = [], [], []
    for run in a.runs:
        try:
            f = load(run)
        except BagUnreadable:
            # bag을 못 읽을 때만: 설정 확인을 먼저 하고, bag 없이 아는 버릴 까닭으로 버린다
            # (비정상 끝이어도 먼저 bag을 읽어 접촉을 센다, 분석 코드 오류는 그대로 올린다)
            if a.check:
                if not g_setup_ok(setup_facts(run)):
                    print(json.dumps({"run": run.name, "setup": "mismatch", "bag": "unreadable"}, ensure_ascii=False))
                    sys.exit(5)
                if why := pre_discard(run):
                    print(json.dumps({"run": run.name, "rtf": None, "discard": why}, ensure_ascii=False))
                    sys.exit(3)
            raise
        why = discard(f)
        if a.check:
            print(json.dumps({"run": run.name, "rtf": f["rtf"], "contacts": f["contacts"], "discard": why},
                             ensure_ascii=False))
            sys.exit(check_code(f))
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
