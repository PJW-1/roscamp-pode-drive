#!/usr/bin/env python3
"""붙어 서기(clean_tuck) 장면 판 판정(사용자 12-12 11:45 지시 B, 기준은 ../README.md 1절 "판 전 기준").

    tuck_judge.py <판 폴더> [--json <파일>]        판 하나: 유효 여부와 기준 (1) · (2) · (3)
    tuck_judge.py --table <판 폴더 ...> --md <파일> [--json <파일>]   여러 판을 합친 표와 종합 판정

판 하나의 끝 코드: 0 유효 · 합격, 4 유효 · 불합격, 2 유효 아님(붙어 서기 없음 · 판정 못 함), 1 읽기 실패.
--table 끝 코드: 0 합격, 4 불합격, 3 판정 못 함(유효 판 < 3).

정의(판 전에 정함, 결과를 본 뒤 바꾸지 않는다):
- 붙어 서기: fleet_record.jsonl에서 pode3에 간 MoveCmd target_id "clean_tuck"이고, 그 goal의 결과(on_move_result)가 성공(ok)인 것.
  성공한 붙어 서기가 하나라도 있는 판만 유효하다(그리고 실행기의 무효 검사 h4_judge.py --check를 통과한 판).
- 서 있는 구간: 붙어 서기 결과 시각부터 pode3에 다음 명령(MoveCmd · MoveOrderCmd · RetreatCmd · DockCmd)이 간 시각까지.
- 떠나는 구간: 다음 명령 시각부터, 참 자세 중심이 그 시각의 중심에서 0.10 m 이상 멀어진 첫 표본까지(없으면 20 s 또는 기록 끝).
  제자리 회전은 이 구간 안에 든다.
- 틈: 몸 발자국(fleet_core.coverage.FOOTPRINT) 둘레를 1 mm 간격 점으로 참 자세(bag /<로봇>/sim/truth)에 놓고,
  시뮬 진열대(site.sim_shelves) 사각형 · 바깥 벽(site.bounds())까지 잰 부호 있는 거리. 창 2 cleaner_judge.contact()와 같은 셈이다
  (진열대 꼭짓점이 몸 안이면 0 이하, 둘레 점이 사각형 안이면 음수).
- 로봇 사이 틈: 두 로봇 발자국 둘레 점(2 mm 간격) 사이 최소 거리. 한 몸의 꼭짓점이 다른 몸 다각형 안이면 0 이하(겹침 깊이는 음수로 근사).
  중심 사이가 0.30 m 넘는 표본은 재지 않는다(몸 반지름 0.0944 m의 세 배).

기준(유효 판마다, 성공한 붙어 서기마다 모두):
  (1) 서 있는 구간과 떠나는 구간의 pode3 진열대 · 벽 최소 틈 >= 0.01 m.
  (2) 비켜 준 운반 로봇(같은 시각 CLEAN_YIELD "tucks in for <로봇>")이
      (a) 붙어 서기 명령 시각부터 떠나는 구간 끝 + 60 s 창 안에서 운반 로봇 중심이 붙어 설 자리에서 NEAR_M(0.40 m) 안으로 들어왔다면,
          가장 가까웠던 때 뒤에 그 거리보다 AWAY_M(0.30 m) 더 멀어진다(지나가거나 비켜 간다). 들어오지 않았으면 "해당 없음"이고 (2)를 떨어뜨리지 않는다,
      (b) 그 창에서 운반 로봇의 진열대 · 벽 틈 > 0, 운반 로봇과 pode3 사이 틈 > 0,
      (c) 그 창에서 운반 로봇 상태(bag /<로봇>/state)가 BLOCKED로 이어진 가장 긴 구간 <= 10 s
          (BLOCKED 표본 사이에 BLOCKED 아닌 틈이 2 s 이하면 이어진 것으로 센다).
  (3) 판 전체(D에서 고침, 사용자 12-12 15:00): pode3 진열대 · 벽 최소 틈 > 0, pode3와 다른 로봇 사이 최소 틈 > 0이고,
      (가) pode3 CLEAN_LAPS_END(설명이 "1 laps done"으로 시작)가 있거나
      (나) 주문이 모두 끝나 판이 닫혔을 때(summary.json all_orders_finished 참 · timed_out 거짓) 청소 로봇이 집(P-1)에 서 있고
           (fleet_record 마지막 pode3 상태 보고가 IDLE, 마지막 참 자세가 P-1 (0.12, 0.10)에서 HOME_NEAR_M 0.08 m 안,
           마지막 pode3 CLEAN_* 사건이 CLEAN_AT_HOME(또는 CLEAN_LAPS_END)이고 그 뒤 pode3에 간 명령 없음) pode3 CLEAN_STUCK 사건이 0.
- 참 자세 표본이 구간에 없으면 그 항목은 None이고 그 판은 "판정 못 함"(유효 판 수에 넣지 않는다).
시각: fleet_record의 t와 참 자세 header 시각(시뮬 시계)을 같은 시계로 본다. 상태 메시지는 bag 기록 시각을 pode3 참 자세의
(기록 시각, header 시각) 짝으로 시뮬 시계에 옮긴다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import sys
from pathlib import Path

GAP_STAND_MIN = 0.01
LEAVE_M = 0.10
LEAVE_CAP_S = 20.0
PASS_WINDOW_S = 60.0
MATCH_S = 0.2  # 다른 로봇 참 자세를 같은 시각으로 볼 수 있는 차(리뷰 뒤 고침)
MISS_MAX = 0.01  # 맞는 표본이 없는 기준 표본이 이 비율을 넘으면 그 항목은 판정 못 함
NEAR_M = 0.40  # 운반 로봇이 붙어 설 자리 둘레로 왔다고 보는 중심 거리
AWAY_M = 0.30  # 가장 가까웠던 뒤 이만큼 더 멀어지면 지나간 것
BLOCKED_MAX_S = 10.0
BLOCKED_LINK_S = 2.0
ROBOT_NEAR_M = 0.30
CLEANER = "pode3"
CMDS = ("MoveCmd", "MoveOrderCmd", "RetreatCmd", "DockCmd")
TUCK = "clean_tuck"
VALID_MIN = 3
SCENE_SHELF = (0.704, 0.364, 1.014, 0.404)  # 남쪽 서쪽 진열대(남동 모서리 (1.014, 0.364)가 사용자가 말한 장면 자리)
SCENE_NEAR_M = 0.15  # 붙어 설 자리에서 그 진열대까지 유클리드 거리(기록만)
HOME_P1 = (0.12, 0.10)  # v7 P-1(fleet_map_v7.yaml)
HOME_NEAR_M = 0.08  # 집에 서 있다고 보는 참 자세 거리(주차 칸 사이 0.26 m, B 판 주차 참 자세는 P-1에서 0.013 ~ 0.040 m)


# ---- 기하 ----
def perimeter(footprint, step):
    out = []
    poly = list(footprint)
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out


def place(np, local, xs, ys, yaws):
    c, s = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
    px, py = local[:, 0][None, :], local[:, 1][None, :]
    return np.stack([xs[:, None] + c * px - s * py, ys[:, None] + s * px + c * py], axis=-1)


def rect_gap(np, pts, r):
    x0, y0, x1, y1 = r
    px, py = pts[..., 0], pts[..., 1]
    dx = np.maximum(np.maximum(x0 - px, 0.0), px - x1)
    dy = np.maximum(np.maximum(y0 - py, 0.0), py - y1)
    inside = -np.minimum(np.minimum(px - x0, x1 - px), np.minimum(py - y0, y1 - py))
    d = np.where((dx > 0) | (dy > 0), np.hypot(dx, dy), inside)
    return d.min(axis=1)


def points_in_poly(np, pts, poly):
    """점들(N x Q x 2)이 다각형(N x V x 2) 안이면 참 -> N x Q."""
    ax, ay = poly[:, None, :, 0], poly[:, None, :, 1]
    bx, by = np.roll(poly[..., 0], -1, axis=1)[:, None, :], np.roll(poly[..., 1], -1, axis=1)[:, None, :]
    cx, cy = pts[..., 0][..., None], pts[..., 1][..., None]
    with np.errstate(divide="ignore", invalid="ignore"):
        cross = ((ay > cy) != (by > cy)) & (cx < ax + (cy - ay) * (bx - ax) / (by - ay))
    return (cross.sum(axis=-1) % 2) == 1


def site_gaps(np, geom, arr):
    """참 자세 배열(N x 4: t, x, y, yaw) -> (진열대 틈 N, 벽 틈 N)."""
    foot = np.array(geom["footprint"], dtype=float)
    local = np.array(perimeter(geom["footprint"], 0.001), dtype=float)
    bx0, by0, bx1, by1 = geom["bounds"]
    shelf, wall = [], []
    for i in range(0, len(arr), 2000):
        a = arr[i:i + 2000]
        pts = place(np, local, a[:, 1], a[:, 2], a[:, 3])
        wall.append(np.minimum(np.minimum(pts[..., 1] - by0, by1 - pts[..., 1]),
                               np.minimum(pts[..., 0] - bx0, bx1 - pts[..., 0])).min(axis=1))
        poly = place(np, foot, a[:, 1], a[:, 2], a[:, 3])
        sg = np.full(len(a), np.inf)
        for r in geom["shelves"]:
            g = rect_gap(np, pts, r)
            corners = np.array([[[r[0], r[1]], [r[0], r[3]], [r[2], r[1]], [r[2], r[3]]]] * len(a), dtype=float)
            g = np.where(points_in_poly(np, corners, poly).any(axis=1), np.minimum(g, 0.0), g)
            sg = np.minimum(sg, g)
        shelf.append(sg)
    if not shelf:
        return np.zeros(0), np.zeros(0)
    return np.concatenate(shelf), np.concatenate(wall)


def robot_gaps(np, geom, a, b):
    """같은 시각 두 로봇 자세(N x 4 둘) -> 틈 N(중심 사이가 ROBOT_NEAR_M 넘으면 inf)."""
    foot = np.array(geom["footprint"], dtype=float)
    local = np.array(perimeter(geom["footprint"], 0.002), dtype=float)
    out = np.full(len(a), np.inf)
    near = np.hypot(a[:, 1] - b[:, 1], a[:, 2] - b[:, 2]) <= ROBOT_NEAR_M
    idx = np.nonzero(near)[0]
    for i in range(0, len(idx), 200):
        k = idx[i:i + 200]
        pa = place(np, local, a[k, 1], a[k, 2], a[k, 3])
        pb = place(np, local, b[k, 1], b[k, 2], b[k, 3])
        d = np.sqrt(((pa[:, :, None, :] - pb[:, None, :, :]) ** 2).sum(-1)).min(axis=(1, 2))
        polya = place(np, foot, a[k, 1], a[k, 2], a[k, 3])
        polyb = place(np, foot, b[k, 1], b[k, 2], b[k, 3])
        inside = points_in_poly(np, pa, polyb).any(axis=1) | points_in_poly(np, pb, polya).any(axis=1)
        out[k] = np.where(inside, -d, d)
    return out


def default_geom() -> dict:
    from fleet_core.coverage import FOOTPRINT
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    return {"footprint": [list(p) for p in FOOTPRINT], "bounds": list(site.bounds()),
            "shelves": [list(r) for r in (getattr(site, "sim_shelves", None) or [])]}


# ---- 입력 ----
def read_record(run: Path):
    out = []
    for line in (run / "fleet_record.jsonl").read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if isinstance(r, dict):
            out.append(r)
    return out


def read_bag(run: Path, robots):
    """{로봇: [(stamp, x, y, yaw)]}, {로봇: [(기록 시각, state)]}, pode3 (기록 시각, stamp) 짝."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [f"/{r}/sim/truth" for r in robots] + [f"/{r}/state" for r in robots]
    want = [t for t in want if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    truth = {r: [] for r in robots}
    state = {r: [] for r in robots}
    pairs = []
    while reader.has_next():
        topic, data, t = reader.read_next()
        m = deserialize_message(data, cls[topic])
        robot = topic.split("/")[1]
        if topic.endswith("/sim/truth"):
            pose = m.pose.pose if hasattr(m.pose, "pose") else m.pose
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            truth[robot].append((stamp, pose.position.x, pose.position.y, yaw))
            if robot == CLEANER:
                pairs.append((t * 1e-9, stamp))
        else:
            state[robot].append((t * 1e-9, m.state))
    return truth, state, pairs


def rec_to_sim(pairs):
    pairs.sort()
    ts = [p[0] for p in pairs]

    def conv(t):
        if not pairs:
            return None
        k = bisect.bisect_left(ts, t)
        k = min(max(k, 1), len(pairs) - 1) if len(pairs) > 1 else 0
        if len(pairs) == 1:
            return pairs[0][1] + (t - pairs[0][0])
        (t0, s0), (t1, s1) = pairs[k - 1], pairs[k]
        return s0 + (t - t0) * ((s1 - s0) / (t1 - t0) if t1 > t0 else 1.0)
    return conv


# ---- 판 하나 ----
def tucks(rec):
    """pode3 clean_tuck 명령마다 {goal_id, sent_t, target, carrier, end, ok, result_t, next_t}."""
    out, open_ = [], None
    yields = [(r["t"], r.get("detail", "")) for r in rec
              if r.get("out") == "EventOut" and r.get("code") == "CLEAN_YIELD" and r.get("robot") == CLEANER]
    for r in rec:
        t, o, inp = r.get("t"), r.get("out"), r.get("in")
        if t is None:
            continue
        if o in CMDS and r.get("robot") == CLEANER:
            if open_ is not None:
                if open_["end"] is None:
                    open_.update(end="끊김", result_t=t)
                if open_["next_t"] is None:
                    open_["next_t"] = t
                open_ = None
            if o == "MoveCmd" and r.get("target_id") == TUCK:
                carrier = None
                for ty, d in yields:
                    if abs(ty - t) <= 0.5:
                        m = re.search(r"tucks in for (\w+)", d)
                        carrier = m.group(1) if m else carrier
                open_ = {"goal_id": r.get("goal_id"), "sent_t": t, "target": [r.get("x"), r.get("y"), r.get("yaw")],
                         "carrier": carrier, "end": None, "ok": None, "result_t": None, "next_t": None}
                out.append(open_)
        elif o == "CancelCmd" and open_ is not None and r.get("robot") == CLEANER and r.get("goal_id") == open_["goal_id"]:
            if open_["end"] is None:
                open_.update(end="끊김", result_t=t)
        elif inp == "on_move_result" and open_ is not None:
            args = r.get("args") or []
            if len(args) >= 3 and args[0] == CLEANER and args[1] == open_["goal_id"] and open_["end"] is None:
                open_.update(end="결과", ok=bool(args[2]), result_t=t)
    return out


def span_min(np, t_arr, vals, t0, t1):
    k = np.nonzero((t_arr >= t0 - 1e-9) & (t_arr <= t1 + 1e-9))[0]
    if len(k) == 0:
        return None, None
    j = k[int(vals[k].argmin())]
    return float(vals[j]), float(t_arr[j])


def blocked_spans(samples, t0, t1):
    """[(시각, state)] -> t0..t1 안의 BLOCKED 구간 [(시작, 끝)](BLOCKED_LINK_S 이하 틈은 잇는다)."""
    spans, cur, last_b = [], None, None
    for t, s in samples:
        if not t0 <= t <= t1:
            continue
        if s == "BLOCKED":
            if cur is not None and last_b is not None and t - last_b <= BLOCKED_LINK_S:
                cur[1] = t
            else:
                if cur is not None:
                    spans.append(tuple(cur))
                cur = [t, t]
            last_b = t
    if cur is not None:
        spans.append(tuple(cur))
    return spans


def home_at_close(run: Path, rec, a3) -> dict:
    """(3)(나): 주문이 모두 끝나 판이 닫혔을 때 청소 로봇이 P-1에 서 있고 CLEAN_STUCK 0인가."""
    out = {"ok": False, "why": ""}
    try:
        summ = json.loads((run / "summary.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        out["why"] = "summary.json 없음"
        return out
    done = summ.get("checks", {}).get("all_orders_finished", {}).get("value") is True and summ.get("timed_out") is False
    ev3 = [r for r in rec if r.get("out") == "EventOut" and r.get("robot") == CLEANER]
    stuck = sum(1 for r in ev3 if r.get("code") == "CLEAN_STUCK")
    clean_ev = [r for r in ev3 if str(r.get("code", "")).startswith("CLEAN_")]
    last_ev = clean_ev[-1] if clean_ev else None
    after = [r for r in rec if r.get("out") in CMDS and r.get("robot") == CLEANER
             and last_ev is not None and r.get("t", -1) > last_ev["t"]]
    states = [r for r in rec if r.get("in") == "on_robot_state" and r.get("args") and r["args"][0] == CLEANER]
    last_state = states[-1]["args"][4] if states else None
    last_xy = (float(a3[-1, 1]), float(a3[-1, 2])) if len(a3) else None
    near = None if last_xy is None else math.hypot(last_xy[0] - HOME_P1[0], last_xy[1] - HOME_P1[1])
    at_home = (last_ev is not None and last_ev.get("code") in ("CLEAN_AT_HOME", "CLEAN_LAPS_END") and not after
               and last_state == "IDLE" and near is not None and near <= HOME_NEAR_M)
    out.update(orders_done=done, timed_out=summ.get("timed_out"), clean_stuck=stuck,
               last_clean_event=None if last_ev is None else [last_ev["t"], last_ev.get("code"), last_ev.get("detail")],
               cmds_after=len(after), last_state=last_state, last_truth_xy=last_xy, home_dist_m=near,
               ok=bool(done and at_home and stuck == 0))
    out["why"] = ", ".join(x for x, bad in (("주문 안 끝남", not done), ("집 아님", not at_home),
                                           (f"CLEAN_STUCK {stuck}", stuck)) if bad) or "집에 섬"
    return out


def judge_run(run: Path, geom=None, data=None) -> dict:
    import numpy as np
    geom = geom or default_geom()
    rec = read_record(run)
    robots = sorted({r.get("robot") for r in rec if r.get("out") in CMDS and r.get("robot")} | {CLEANER})
    truth, state, pairs = data if data is not None else read_bag(run, robots)
    conv = rec_to_sim(pairs)
    state_sim = {r: [(conv(t), s) for t, s in v] for r, v in state.items()}
    arr = {r: np.array(v, dtype=float).reshape(-1, 4) for r, v in truth.items()}
    a3 = arr.get(CLEANER, np.zeros((0, 4)))
    shelf3, wall3 = site_gaps(np, geom, a3)
    site3 = np.minimum(shelf3, wall3) if len(a3) else np.zeros(0)
    t3 = a3[:, 0] if len(a3) else np.zeros(0)
    end_t = max([r["t"] for r in rec if isinstance(r.get("t"), (int, float))] or [0.0])
    laps_end = [r for r in rec if r.get("out") == "EventOut" and r.get("code") == "CLEAN_LAPS_END" and r.get("robot") == CLEANER]
    res = {"run": str(run), "n_truth": {r: len(v) for r, v in truth.items()}, "tucks": []}

    def at(t_arr, t):
        k = int(np.searchsorted(t_arr, t))
        return min(max(k, 0), len(t_arr) - 1)

    def other_on(robot, t_arr_ref):
        """다른 로봇 자세를 기준 시각들에 맞춘 배열(가장 가까운 이전 표본)과, 그 표본이 MATCH_S 안인지(mask).
        리뷰 뒤 고침: 기록 범위 밖이나 빈 틈에서 먼 표본을 쓰지 않는다. 맞는 표본이 없으면 (None, None)."""
        b = arr.get(robot)
        if b is None or not len(b):
            return None, None
        k = np.clip(np.searchsorted(b[:, 0], t_arr_ref, side="right") - 1, 0, len(b) - 1)
        ok = np.abs(b[k, 0] - t_arr_ref) <= MATCH_S
        return b[k], ok

    for w in tucks(rec):
        item = dict(w)
        tx, ty = w["target"][0], w["target"][1]
        r0 = SCENE_SHELF
        item["scene_corner"] = (tx is not None and math.hypot(max(r0[0] - tx, 0.0, tx - r0[2]),
                                                               max(r0[1] - ty, 0.0, ty - r0[3])) <= SCENE_NEAR_M)
        if w["ok"] and len(a3):
            r_t = w["result_t"]
            n_t = w["next_t"] if w["next_t"] is not None else end_t
            # 떠나는 구간 끝
            k0 = at(t3, n_t)
            c0 = a3[k0, 1:3]
            leave_end = None
            for k in range(k0, len(a3)):
                if a3[k, 0] > n_t + LEAVE_CAP_S:
                    break
                if math.dist(a3[k, 1:3], c0) >= LEAVE_M:
                    leave_end = float(a3[k, 0])
                    break
            if leave_end is None:
                leave_end = min(n_t + LEAVE_CAP_S, float(t3[-1]))
            g_stand, t_stand = span_min(np, t3, site3, r_t, n_t)
            g_leave, t_leave = span_min(np, t3, site3, n_t, leave_end)
            g_app, t_app = span_min(np, t3, site3, w["sent_t"], r_t)
            item.update(stand=[r_t, n_t], leave=[n_t, leave_end], gap_stand=g_stand, gap_stand_t=t_stand,
                        gap_leave=g_leave, gap_leave_t=t_leave, gap_approach=g_app, gap_approach_t=t_app)
            gs = [g for g in (g_stand, g_leave) if g is not None]
            # 리뷰 뒤 고침: 한 구간이라도 표본이 없으면 판정 못 함. 서 있는 구간이 0.2 s 이하(결과 바로 뒤 다음 명령)면 표본이 없을 수 있어 뺀다
            missing = g_leave is None or (g_stand is None and n_t - r_t > 0.2)
            item["c1"] = None if missing else (min(gs) >= GAP_STAND_MIN)
            # (2) 운반 로봇
            car = w["carrier"]
            win = (w["sent_t"], leave_end + PASS_WINDOW_S)
            item["window2"] = list(win)
            b = arr.get(car) if car else None
            if b is None or not len(b):
                item.update(c2=None, c2_why="운반 로봇 참 자세 없음")
            else:
                kb = np.nonzero((b[:, 0] >= win[0]) & (b[:, 0] <= win[1]))[0]
                seg = b[kb]
                crossed, came = None, False
                d_min = None
                if len(seg):
                    d = np.hypot(seg[:, 1] - tx, seg[:, 2] - ty)
                    k = int(d.argmin())
                    d_min = float(d[k])
                    came = d_min <= NEAR_M
                    if came:
                        far = np.nonzero(d[k:] >= d_min + AWAY_M)[0]
                        crossed = float(seg[k + far[0], 0]) if len(far) else None
                sh, wl = site_gaps(np, geom, seg) if len(seg) else (np.zeros(0), np.zeros(0))
                car_site = float(np.minimum(sh, wl).min()) if len(seg) else None
                a3w, okm = other_on(CLEANER, seg[:, 0]) if len(seg) else (None, None)
                miss2 = None if okm is None else float(1.0 - okm.mean())
                rg = robot_gaps(np, geom, seg[okm], a3w[okm]) if okm is not None and okm.any() else np.zeros(0)
                car_robot = float(rg.min()) if len(rg) else None
                n_state = sum(1 for t, _ in state_sim.get(car, []) if t is not None and win[0] <= t <= win[1])
                spans = blocked_spans(state_sim.get(car, []), *win)
                longest = max([e - s for s, e in spans] or [0.0])
                item.update(carrier_came=bool(came), carrier_closest_m=None if d_min is None else round(d_min, 4),
                            carrier_crossed_t=crossed, carrier_site_gap=car_site,
                            carrier_cleaner_gap=None if car_robot is None or car_robot == math.inf else car_robot,
                            carrier_blocked_spans=[[round(s, 2), round(e, 2)] for s, e in spans],
                            carrier_blocked_longest_s=round(longest, 2))
                ok_pass = (not came) or crossed is not None
                ok_contact = (car_site is not None and car_site > 0) and (car_robot is None or car_robot > 0)
                item.update(carrier_state_samples=n_state, carrier_unmatched=miss2)
                item["c2"] = bool(ok_pass and ok_contact and longest <= BLOCKED_MAX_S)
                if n_state == 0 or miss2 is None or miss2 > MISS_MAX or not len(seg):
                    item["c2"] = None  # 리뷰 뒤 고침: 상태 · 자세 표본이 모자라면 판정 못 함(0 s · 접촉 없음으로 넘기지 않는다)
                why = []
                if not came:
                    why.append(f"해당 없음(가장 가까이 {d_min if d_min is not None else float('nan'):.2f} m)")
                if not ok_pass:
                    why.append("지나가지 못함")
                if not ok_contact:
                    why.append("접촉")
                if longest > BLOCKED_MAX_S:
                    why.append(f"BLOCKED {longest:.1f} s")
                item["c2_why"] = ", ".join(why)
        res["tucks"].append(item)
    ok_tucks = [w for w in res["tucks"] if w["ok"]]
    # (3) 판 전체
    others, miss3 = [], {}
    for r in robots:
        if r == CLEANER or not len(a3):
            continue
        b, okm = other_on(r, t3)
        miss3[r] = None if okm is None else round(float(1.0 - okm.mean()), 4)
        if b is not None and okm.any():
            g = robot_gaps(np, geom, a3[okm], b[okm])
            others.append((float(g.min()), r, float(t3[okm][int(g.argmin())])))
    rob_min = min(others) if others else None
    res["robot_unmatched"] = miss3
    shelf_min = (float(shelf3.min()), float(t3[int(shelf3.argmin())])) if len(a3) else None
    wall_min = (float(wall3.min()), float(t3[int(wall3.argmin())])) if len(a3) else None
    laps_ok = any(str(r.get("detail", "")).startswith("1 laps done") for r in laps_end)
    res.update(laps_end=[[r["t"], r.get("detail")] for r in laps_end], cleaner_shelf_min=shelf_min, cleaner_wall_min=wall_min,
               cleaner_robot_min=None if rob_min is None or rob_min[0] == math.inf else rob_min)
    c3_contact = (shelf_min is not None and shelf_min[0] > 0 and wall_min[0] > 0
                  and (rob_min is None or rob_min[0] > 0))
    # (나) 주문이 모두 끝나 판이 닫혔을 때 집에 서 있음(D에서 더함)
    closed = home_at_close(run, rec, a3)
    res["closed"] = closed
    end_ok = laps_ok or closed["ok"]
    res["c3"] = bool(end_ok and c3_contact) if len(a3) else None
    if any(v is None or v > MISS_MAX for v in miss3.values()):
        res["c3"] = None  # 리뷰 뒤 고침: 다른 로봇 참 자세가 없거나 모자라면 판정 못 함
    res["c3_why"] = ", ".join(x for x, bad in (
        ("CLEAN_LAPS_END 없음 · 닫힐 때 " + closed["why"], not end_ok), ("pode3 접촉", len(a3) and not c3_contact)) if bad)
    if not (run / "VALID").is_file():
        res["valid"], res["verdict"] = False, "무효 검사 안 거침(VALID 없음)"  # 리뷰 뒤 고침: 실행기의 무효 검사를 통과한 판만
    elif not ok_tucks:
        res["valid"], res["verdict"] = False, "붙어 서기 없음"
    elif any(w.get("c1") is None or w.get("c2") is None for w in ok_tucks) or res["c3"] is None:
        res["valid"], res["verdict"] = False, "판정 못 함"
    else:
        res["valid"] = True
        res["verdict"] = "합격" if all(w["c1"] and w["c2"] for w in ok_tucks) and res["c3"] else "불합격"
    return res


def r4(v):
    return "-" if v is None else f"{v:.4f}"


def table(results) -> str:
    lines = ["| 판 | 유효 | 판정 | 붙어 서기(성공) · 자리 · 운반 로봇 | (1) 서 있는 · 떠나는 최소 틈 m | (2) 지나감 · 운반 로봇 틈(진열대 · 벽 / pode3) · BLOCKED 최장 s | (3) CLEAN_LAPS_END 또는 닫힐 때 집 · pode3 진열대 / 벽 / 로봇 최소 틈 m |",
             "|---|---|---|---|---|---|---|"]
    for r in results:
        name = Path(r["run"]).name
        ok = [w for w in r["tucks"] if w["ok"]]
        if not ok:
            tk = f"{len(r['tucks'])}건 명령, 성공 0" if r["tucks"] else "없음"
            c1 = c2 = "-"
        else:
            tk = "; ".join(f"#{w['goal_id']} {w['sent_t']:.1f} s ({w['target'][0]:.3f}, {w['target'][1]:.3f})"
                           f"{' 장면 자리' if w['scene_corner'] else ''} → {w['carrier']}" for w in ok)
            c1 = "; ".join(f"{r4(w.get('gap_stand'))} · {r4(w.get('gap_leave'))} {'OK' if w.get('c1') else 'X'}" for w in ok)
            c2 = "; ".join(f"{('지나감 ' + format(w['carrier_crossed_t'], '.1f') + ' s') if w.get('carrier_crossed_t') else ('안 옴' if not w.get('carrier_came') else '못 지나감')} · "
                           f"{r4(w.get('carrier_site_gap'))} / {r4(w.get('carrier_cleaner_gap'))} · {w.get('carrier_blocked_longest_s')} "
                           f"{('OK ' + w.get('c2_why', '')).strip() if w.get('c2') else 'X ' + w.get('c2_why', '')}" for w in ok)
        le = "있음" if r["laps_end"] else ("닫힘 · 집" if r.get("closed", {}).get("ok") else "없음")
        sm, wm, rm = r["cleaner_shelf_min"], r["cleaner_wall_min"], r["cleaner_robot_min"]
        c3 = (f"{le} · {r4(sm[0]) if sm else '-'} / {r4(wm[0]) if wm else '-'} / {r4(rm[0]) if rm else '-'}"
              f" {'OK' if r['c3'] else 'X ' + r.get('c3_why', '')}")
        lines.append(f"| {name} | {'예' if r['valid'] else '아니오'} | {r['verdict']} | {tk} | {c1} | {c2} | {c3} |")
    return "\n".join(lines) + "\n"


def overall(results):
    valid = [r for r in results if r["valid"]]
    if any(r["verdict"] == "불합격" for r in valid):
        return "불합격", 4
    if len(valid) < VALID_MIN:
        return f"판정 못 함(유효 {len(valid)}판 < {VALID_MIN})", 3
    return f"합격(유효 {len(valid)}판)", 0


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--table", action="store_true")
    ap.add_argument("--md")
    a = ap.parse_args(argv)
    if a.table:
        results = [json.loads(Path(p).read_text(encoding="utf-8")) for p in a.runs]
        verdict, code = overall(results)
        text = table(results) + f"\n종합: **{verdict}**\n"
        if a.md:
            Path(a.md).write_text(text, encoding="utf-8")
        if a.json:
            Path(a.json).write_text(json.dumps({"verdict": verdict, "runs": results}, ensure_ascii=False, indent=1), encoding="utf-8")
        print(text)
        return code
    run = Path(a.runs[0])
    if a.json:
        Path(a.json).unlink(missing_ok=True)  # 리뷰 뒤 고침: 읽기가 실패하면 옛 판정이 남지 않게
    try:
        res = judge_run(run)
    except Exception as exc:  # 읽기 실패
        print(f"read failed: {exc!r}", file=sys.stderr)
        return 1
    text = json.dumps(res, ensure_ascii=False, indent=1, default=float)
    if a.json:
        Path(a.json).write_text(text, encoding="utf-8")
    print(text)
    return 0 if res["verdict"] == "합격" else 4 if res["verdict"] == "불합격" else 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
