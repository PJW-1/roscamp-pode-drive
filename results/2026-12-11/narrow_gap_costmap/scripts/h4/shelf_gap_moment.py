#!/usr/bin/env python3
"""진열대 최소 틈의 순간 분석(2026-12-11 좁은 틈 costmap 회귀, H4 셋째 판 2.4 mm).

    python3 shelf_gap_moment.py <판 폴더>... [--md 표.md] [--json 결과.json]

ROS와 설치본을 source하고 돌린다(bag 읽기). 판 폴더는 아무 판이나 받는다(fleet_record.jsonl, bag/).
틈의 정의와 기하는 원본 analyze_gz.gaps(results/2026-12-02/cleaner_v7_stuck/gz, 그 자리에서 import)와 같다:
참 자세(bag의 /<로봇>/sim/truth)에 놓은 Nav2 발자국(fleet_core.coverage.FOOTPRINT)과 fleet map arena_v7의
진열대 · 칸막이 사각형(SITE.shelves) 사이 거리, 로봇 중심이 그 사각형 0.15 m 안일 때만, pode1 표본 하나 걸러
(pode1이 시계, 다른 로봇은 그때까지 온 마지막 표본). 그래서 판 전체 최소는 analyze_h4의 truth_gaps.shelf와 같다.
pode1 참 자세가 없는 판(12-01 판 등)은 원본처럼 재지 않고(None) 표에 그렇게 적는다.
판을 하나씩 돌려 --json으로 남긴 뒤, 그 json들을 인자로 다시 주면 bag을 읽지 않고 표만 합친다.

시각: fleet_record · 참 자세 · plan · costmap · tf는 시뮬 시각(header)이다. bag에 /clock이 없고 cmd_vel에는 header가 없어,
cmd_vel 시각만 bag 벽시계를 참 자세 메시지의 (벽시계, header) 짝 사이로 선형으로 옮긴다(짝 사이 0.5 s 넘게 비면 버림).
costmap 칸: global(map 틀)은 지도 점 그대로, local(odom 틀)은 t 직전 odom→base_footprint와 그 tf 시각으로 보간한
참 자세를 짝으로 지도 점을 odom에 옮겨 읽는다(라이다 장애물이 찍히는 자리). tf가 없거나 0.2 s 넘게 묵었거나 tf 시각의
참 자세가 없으면 local 값은 내지 않고 까닭을 적는다. 표에 격자 시각 · tf 시각과 t의 차도 적는다.
fleet_record: MoveOrderCmd 갱신은 덧붙일 구간만 싣고, 로봇이 ORDER_UPDATE_REJECTED로 거절하면 이전 goal로 되돌린다.

판마다 내는 것:
- 최소 틈 순간: 시각, 로봇(청소 · 운반), 진열대와 면(또는 모서리), 몸의 어느 점(로봇 좌표)이 가장 가까웠나
- 그 로봇이 하던 일: fleet_record의 마지막 명령(MoveCmd target_id · MoveOrderCmd 구간 · Retreat · Dock),
  결과가 왔는지, 관제가 받은 상태(RobotState.state), 앞 10 s의 CLEAN_* 사건
- 움직임: 참 자세로 잰 앞뒤 속도와 회전 속도, bag의 cmd_vel(있으면)
- 계획 선: bag의 /<로봇>/plan(있으면, t 직전) 또는 관제가 보낸 MoveCmd · 구간 경로, 그 선에서 그 진열대까지 거리와
  참 중심이 선에서 벗어난 거리
- costmap 칸 값: bag의 /<로봇>/local_costmap/costmap · global_costmap/costmap(있는 것만, t 직전)에서
  가장 가까운 진열대 점과 로봇 중심의 칸
- 갈래별 최소: (진열대 · 면, 역할, 하던 일) 갈래마다 최소 틈. 판끼리 같은 자리 · 같은 역할을 견주는 데 쓴다
"""
from __future__ import annotations

import argparse
import bisect
import copy
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
sys.path.insert(0, str(REPO / "results" / "2026-12-02" / "cleaner_v7_stuck" / "gz"))
sys.path.append(str(REPO / "pc" / "fleet_core"))
import analyze_gz as gz  # noqa: E402 - 원본 그대로(같은 정의 · 기하)

NEAR_M = 0.15  # analyze_gz.gaps와 같다: 로봇 중심이 진열대 사각형에서 이만큼 안일 때만 잰다
UNDER_M = 0.02  # 최소 순간 앞뒤로 틈이 이 아래였던 구간 길이를 적는다
EVENT_WINDOW_S = 10.0
SHELF_NAMES = {  # fleet_map_v7.yaml의 주석 이름. 다른 지도는 번호로 적는다
    (0.654, 0.754, 1.574, 0.794): "진열대 A(북쪽 긴)",
    (0.704, 0.364, 1.014, 0.404): "남쪽 서쪽 진열대",
    (1.264, 0.364, 1.574, 0.404): "남쪽 동쪽 진열대",
    (0.24, 0.0, 0.26, 0.1): "충전 칸막이 1",
    (0.5, 0.0, 0.52, 0.1): "충전 칸막이 2",
}
KIND = re.compile(r"_\d+$")


# ---- 기하(순수 함수) ----

def shelf_name(i: int, r) -> str:
    return SHELF_NAMES.get(tuple(round(v, 3) for v in r), f"진열대 {i}")


def closest_on_seg(p, a, b):
    """선분 ab 위에서 p에 가장 가까운 점."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    k = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy)
                                               / (dx * dx + dy * dy)))
    return (a[0] + k * dx, a[1] + k * dy)


def crossing(a, b, c, d):
    """선분 ab와 cd가 gz.seg_gap처럼 엇갈리면(양쪽 모두 반대편) 교점, 아니면 None."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    s1, s2 = side(a, b, c), side(a, b, d)
    if not (s1 * s2 < 0 and side(c, d, a) * side(c, d, b) < 0):
        return None
    k = s1 / (s1 - s2)  # cd 위의 비율
    return (c[0] + k * (d[0] - c[0]), c[1] + k * (d[1] - c[1]))


def closest_pair(poly, rect):
    """다각형 poly와 사각형 rect(x0, y0, x1, y1) 사이 거리(gz.poly_gap과 같은 값)와 가장 가까운 두 점(몸 점, 진열대 점).
    변이 엇갈려 틈이 0이면 두 점 모두 그 교점(진열대 변 위)이다."""
    box = gz.rect(rect)
    gap = gz.poly_gap(poly, box)
    if gap == 0.0:
        for i in range(len(poly)):
            for j in range(4):
                x = crossing(poly[i], poly[(i + 1) % len(poly)], box[j], box[(j + 1) % 4])
                if x is not None:
                    return gap, x, x
    best = (math.inf, None, None)
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        for j in range(4):
            c, d = box[j], box[(j + 1) % 4]
            for p, q in ((a, closest_on_seg(a, c, d)), (b, closest_on_seg(b, c, d)),
                         (closest_on_seg(c, a, b), c), (closest_on_seg(d, a, b), d)):
                dist = math.dist(p, q)
                if dist < best[0]:
                    best = (dist, p, q)
    return gap, best[1], best[2]


def face_of(q, rect, eps=1e-6) -> str:
    """진열대 사각형 위의 점 q가 놓인 면(남 · 북 · 서 · 동) 또는 모서리."""
    x0, y0, x1, y1 = rect
    ns = "남" if abs(q[1] - y0) < eps else "북" if abs(q[1] - y1) < eps else ""
    ew = "서" if abs(q[0] - x0) < eps else "동" if abs(q[0] - x1) < eps else ""
    if ns and ew:
        return f"{ns}{ew} 모서리"
    return f"{ns or ew}쪽 면" if ns or ew else "안"


def to_body(p, pose):
    """지도 점 p를 로봇 좌표(앞 +x, 왼쪽 +y)로."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[0] - x, p[1] - y
    return (c * dx + s * dy, -s * dx + c * dy)


def body_part(local) -> str:
    """몸 점의 로봇 좌표 -> 쉬운 이름(앞 · 뒤, 왼 · 오른)."""
    fb = "앞" if local[0] > 0.02 else "뒤" if local[0] < -0.02 else "가운데"
    lr = "왼쪽" if local[1] > 0.02 else "오른쪽" if local[1] < -0.02 else ""
    return f"{fb} {lr}".strip()


def polyline_rect_gap(points, rect):
    """꺾은선(지도 점들)과 사각형 사이 최소 거리. 선이 사각형 안을 지나면 0."""
    pts = [tuple(p[:2]) for p in points]
    if not pts:
        return None
    x0, y0, x1, y1 = rect
    if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts):
        return 0.0
    box = gz.rect(rect)
    segs = list(zip(pts, pts[1:])) or [(pts[0], pts[0])]
    return min(gz.seg_gap(a, b, box[j], box[(j + 1) % 4]) for a, b in segs for j in range(4))


def point_polyline(p, points):
    pts = [tuple(q[:2]) for q in points]
    if not pts:
        return None
    segs = list(zip(pts, pts[1:])) or [(pts[0], pts[0])]
    return min(math.dist(p, closest_on_seg(p, a, b)) for a, b in segs)


def grid_value(grid, x, y):
    """OccupancyGrid(dict: res, ox, oy, w, h, data) 칸 값. 지도 밖이면 None. 원점 회전은 없다고 본다."""
    i, j = math.floor((x - grid["ox"]) / grid["res"]), math.floor((y - grid["oy"]) / grid["res"])
    if not (0 <= i < grid["w"] and 0 <= j < grid["h"]):
        return None
    return grid["data"][j * grid["w"] + i]


def odom_point(p_map, truth_pose, odom_base):
    """지도 점 p_map을 그 로봇의 odom 틀로: 참 자세에서 본 상대 위치를 odom→base_footprint(x, y, yaw)에 얹는다.
    local costmap의 라이다 장애물은 odom에서 로봇과의 상대 위치에 찍히므로 AMCL 오차(map→odom)를 타지 않는다."""
    lx, ly = to_body(p_map, truth_pose)
    x, y, yaw = odom_base
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * lx - s * ly, y + s * lx + c * ly)


def pose_at(seq, t, gap_max=0.2):
    """참 자세 표본 seq((t, x, y, yaw) 시각 순)를 t에서 선형 보간한다. 범위 밖이거나 두 표본 사이가 gap_max s보다 길면 None."""
    times = [q[0] for q in seq]
    j = bisect.bisect_left(times, t)
    if j < len(seq) and times[j] == t:
        return tuple(seq[j][1:4])
    if j == 0 or j == len(seq) or times[j] - times[j - 1] > gap_max + 1e-9:  # 딱 gap_max 간격은 받는다
        return None
    a, b = seq[j - 1], seq[j]
    f = (t - a[0]) / (b[0] - a[0])
    dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    yaw = a[3] + f * dyaw
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), math.atan2(math.sin(yaw), math.cos(yaw)))


def costmap_cells(grid, shelf_pt, truth_pose, odom_base, tf_truth=None):
    """costmap 틀(grid['frame'])에 맞춰 진열대 점 · 로봇 중심(t의 참 자세)의 칸 값.
    odom 틀은 odom→base_footprint(odom_base)와 같은 시각의 참 자세(tf_truth)를 짝으로 지도 점을 옮긴다.
    t의 참 자세를 섞으면 tf가 묵은 만큼(0.12 m/s x 0.2 s = 2.4 cm) 칸이 어긋난다. 짝이 없으면 값을 내지 않고 why에 적는다."""
    frame, why = grid.get("frame", ""), None
    if frame.endswith("map"):
        pts = (shelf_pt, truth_pose[:2])
    elif frame.endswith("odom") and odom_base is not None and tf_truth is not None:
        pts = (odom_point(shelf_pt, tf_truth, odom_base), odom_point(truth_pose[:2], tf_truth, odom_base))
    else:
        pts = None
        why = ("t 직전 0.2 s 안 odom→base_footprint 없음" if odom_base is None
               else "tf 시각의 참 자세 없음(참 자세 표본 사이가 벌어짐)" if frame.endswith("odom")
               else f"틀 {frame!r}을 모름")
    return {"frame": frame, "at_shelf_point": pts and grid_value(grid, *pts[0]),
            "at_robot_centre": pts and grid_value(grid, *pts[1]), "why": why}


# ---- 참 자세 표본(analyze_gz.gaps와 같은 셈) ----

def shelf_samples(tr, shelves, near=NEAR_M):
    """gz.gaps의 진열대 셈을 그대로 돌며 (t, 로봇, 진열대 번호, 틈, 자세)를 낸다. t는 반올림 전 값.
    원본처럼 pode1이 시계라 pode1 참 자세가 없으면 아무것도 내지 않는다(원본 truth_gaps.shelf = None)."""
    clock = gz.ROBOTS[0]
    others = [n for n in gz.ROBOTS if n != clock]
    idx = {n: 0 for n in others}
    for t, x, y, yaw in (tr.get(clock) or [])[::2]:
        poses = {clock: (x, y, yaw)}
        for n in others:
            seq = tr.get(n) or []
            while idx[n] + 1 < len(seq) and seq[idx[n] + 1][0] <= t:
                idx[n] += 1
            if seq:
                poses[n] = seq[idx[n]][1:]
        for a in [n for n in gz.ROBOTS if n in poses]:
            ax, ay = poses[a][:2]
            poly = gz.body(*poses[a])
            for k, r in enumerate(shelves):
                if r[0] - near <= ax <= r[2] + near and r[1] - near <= ay <= r[3] + near:
                    yield t, a, k, gz.poly_gap(poly, gz.rect(r)), poses[a]


def min_sample(samples):
    """가장 작은 틈 표본. 같은 값이면 먼저 온 것(gz.gaps의 '<' 비교와 같다)."""
    best = None
    for s in samples:
        if best is None or s[3] < best[3]:
            best = s
    return best


def under_span(samples, robot, shelf, t, limit=UNDER_M, link_s=1.0):
    """t를 품고 같은 로봇 · 진열대 틈이 limit 아래로 이어진 구간(시작, 끝). 그 짝의 표본을 모두 시각 순으로 보고,
    limit 이상인 표본이 끼거나 표본 사이가 link_s를 넘으면 끊는다."""
    seq = sorted((s[0], s[3]) for s in samples if s[1] == robot and s[2] == shelf)
    times = [x[0] for x in seq]
    if t not in times or seq[times.index(t)][1] >= limit:
        return None
    i = j = times.index(t)
    while i > 0 and seq[i - 1][1] < limit and seq[i][0] - seq[i - 1][0] <= link_s:
        i -= 1
    while j + 1 < len(seq) and seq[j + 1][1] < limit and seq[j + 1][0] - seq[j][0] <= link_s:
        j += 1
    return seq[i][0], seq[j][0]


def truth_motion(seq, t, half=0.25):
    """참 자세로 잰 t 앞뒤 half s의 앞뒤 속도(m/s, 몸 앞 방향 +)와 회전 속도(rad/s)."""
    if not seq:
        return None
    times = [s[0] for s in seq]
    i0 = max(0, bisect.bisect_left(times, t - half))
    i1 = min(len(seq) - 1, bisect.bisect_right(times, t + half) - 1)
    if i1 <= i0:
        return None
    a, b = seq[i0], seq[i1]
    dt = b[0] - a[0]
    yaw = (a[3] + b[3]) / 2 if abs(b[3] - a[3]) < math.pi else a[3]
    v = ((b[1] - a[1]) * math.cos(yaw) + (b[2] - a[2]) * math.sin(yaw)) / dt
    w = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])) / dt
    return {"v_mps": round(v, 4), "w_rps": round(w, 3), "dt_s": round(dt, 3)}


def motion_kind(m) -> str:
    if m is None:
        return "모름"
    if abs(m["v_mps"]) < 0.01:
        return "제자리 회전" if abs(m["w_rps"]) > 0.05 else "섬"
    return ("앞으로" if m["v_mps"] > 0 else "뒤로") + (" 돌며 주행" if abs(m["w_rps"]) > 0.3 else " 주행")


# ---- fleet_record: 그 로봇이 하던 일(순수 함수) ----

CMDS = ("MoveCmd", "MoveOrderCmd", "RetreatCmd", "DockCmd")
RESULTS = ("on_move_result", "on_retreat_result", "on_dock_result")
UPDATE_REJECTED = "ORDER_UPDATE_REJECTED"  # pode_fsm results.py, fleet_core order_answers.py REJECTED


class Tracker:
    """fleet_record를 시각 순서로 한 번 훑으며 로봇마다 마지막 명령 · 진행 · 상태 · CLEAN_* 사건을 든다."""

    def __init__(self, rec):
        self.rec, self.i, self.s = rec, 0, {}

    def _robot(self, name):
        return self.s.setdefault(name, {"cmd": None, "done_seq": None, "state": None, "events": []})

    def advance(self, t):
        """t(시뮬 s)까지의 기록을 반영한다. t는 줄지 않게 부른다."""
        while self.i < len(self.rec):
            r = self.rec[self.i]
            rt = r.get("t")
            if rt is not None and rt > t:
                break
            self.i += 1
            if rt is not None:
                self._apply(r, rt)

    def _apply(self, r, rt):
        out, inp = r.get("out"), r.get("in")
        if out == "MoveOrderCmd" and r.get("update_id"):
            # 갱신은 같은 order에 덧붙일 구간만 싣는다(move_orders.py _send_update). 로봇은 앞 구간을 이어 달리고,
            # 진행(on_move_feedback의 마지막 끝난 seq)은 새 goal_id로 이어서 온다
            s = self._robot(r["robot"])
            cmd = s["cmd"]
            if cmd and cmd["out"] == "MoveOrderCmd" and cmd.get("order_id") == r.get("order_id"):
                # 로봇이 갱신을 거절하면(ORDER_UPDATE_REJECTED) 이전 goal이 계속 돈다: 되살릴 수 있게 남긴다
                before = copy.deepcopy({k: v for k, v in cmd.items() if k != "before"})
                segs = {seg["seq_id"]: seg for seg in cmd["base"]}
                segs.update({seg["seq_id"]: {**seg, "sent_t": rt} for seg in r.get("base") or []})
                cmd.update(goal_id=r["goal_id"], update_id=r["update_id"], update_t=rt, result=None,
                           base=[segs[k] for k in sorted(segs)], before=before)
                cmd.pop("cancel_t", None)
                return
        if out in CMDS:
            s = self._robot(r["robot"])
            s["cmd"], s["done_seq"] = {"t": rt, **r, "result": None}, None
            if out == "MoveOrderCmd":
                s["cmd"]["base"] = [{**seg, "sent_t": rt} for seg in r.get("base") or []]
        elif out == "CancelCmd":
            cmd = self._robot(r["robot"])["cmd"]
            if cmd and r.get("goal_id") == cmd.get("goal_id"):
                cmd["cancel_t"] = rt
        elif inp in RESULTS:
            s = self._robot(r["args"][0])
            cmd, goal, reason = s["cmd"], r["args"][1], r["args"][3]
            before = (cmd or {}).get("before")
            # 되살린 이전 goal의 결과는 last_done_seq도 진행으로 친다(results.py on_move_result → _order_result).
            # 지금 goal 결과의 last_done_seq는 반영하지 않는다(fleet_core와 다름, 앞 판 값을 지키려고 남겨 둠)
            last = r["args"][4] if len(r["args"]) > 4 and isinstance(r["args"][4], int) else None
            if cmd and goal == cmd.get("goal_id"):
                if before and str(reason).startswith(UPDATE_REJECTED):
                    s["cmd"] = before  # 거절: 이전 goal과 그 구간으로 되돌린다(order_answers.py _update_failed)
                else:
                    cmd["result"] = {"t": rt, "ok": r["args"][2], "reason": reason}
            elif before and goal == before.get("goal_id"):
                if reason == "SUPERSEDED":
                    cmd.pop("before")  # 갱신이 받아들여졌다
                else:  # 갱신 답 전에 이전 goal이 끝났다(order_answers.py _old_goal_result → _restore)
                    s["cmd"] = {**before, "result": {"t": rt, "ok": r["args"][2], "reason": reason}}
                    self._done_from_result(s, last)
        elif inp == "on_move_feedback":
            s = self._robot(r["args"][0])
            cmd = s["cmd"]
            if cmd and r["args"][1] in (cmd.get("goal_id"), (cmd.get("before") or {}).get("goal_id")):
                s["done_seq"] = r["args"][2]
                if r["args"][1] == cmd.get("goal_id"):
                    cmd.pop("before", None)  # 새 goal 피드백은 갱신 수락: 이전 goal을 놓는다(order_answers.py on_move_feedback)
        elif inp == "on_robot_state":
            a = r["args"]
            self._robot(a[0])["state"] = {"t": rt, "x": a[1], "y": a[2], "yaw": a[3], "state": a[4]}
        elif out == "EventOut" and r.get("robot") and r["code"].startswith("CLEAN"):
            self._robot(r["robot"])["events"].append((round(rt, 1), r["code"], r["detail"]))

    @staticmethod
    def _done_from_result(s, last):
        if last is not None and s["cmd"]["out"] == "MoveOrderCmd":
            s["done_seq"] = last if s["done_seq"] is None else max(s["done_seq"], last)

    def get(self, robot, t, window=EVENT_WINDOW_S):
        s = self._robot(robot)
        return {"cmd": s["cmd"], "done_seq": s["done_seq"], "state": s["state"],
                "clean_events": [e for e in s["events"] if e[0] >= round(t - window, 1)]}


def activity_at(rec, robot, t, window=EVENT_WINDOW_S):
    """t(시뮬 s)에 robot이 받은 마지막 명령과 그 진행, 관제가 받은 상태, 앞 window s의 CLEAN_* 사건."""
    tk = Tracker(rec)
    tk.advance(t)
    return tk.get(robot, t, window)


def current_seg(cmd, done):
    """order의 구간 가운데 지금 달리는 것: 마지막 끝난 seq(done)보다 큰 첫 구간. 모두 끝났으면 마지막 구간."""
    segs = (cmd or {}).get("base") or []
    return next((s for s in segs if done is None or s["seq_id"] > done), segs[-1] if segs else None)


def cmd_summary(act, cleaners, robot):
    """하던 일 한 줄, 갈래 이름(판끼리 견줄 때 쓰는 짧은 이름), 그 명령의 경로 점들."""
    role = "청소" if robot in cleaners else "운반"
    cmd = act["cmd"]
    if cmd is None:
        return role, "명령 없음", f"{role}:none", []
    kind, path = cmd["out"], cmd.get("path") or []
    if kind == "MoveCmd":
        target = cmd.get("target_id", "")
        how = "FollowPath(경로)" if len(path) > 1 else "Nav2 goal"
        text = f"MoveCmd {target} #{cmd['goal_id']}({cmd['t']:.1f} s) {how}, 끝 ({cmd['x']:.3f}, {cmd['y']:.3f})"
        group = f"{role}:{KIND.sub('', target)}"
    elif kind == "MoveOrderCmd":
        cur = current_seg(cmd, act["done_seq"])
        path = (cur or {}).get("path") or []
        mode = cur["mode"] if cur else "?"
        ctrl = (cur or {}).get("controller_id") or ("NavFn + 기본 controller" if mode == "nav_goal" else "")
        upd = f" 갱신 {cmd['update_id']}" if cmd.get("update_id") else ""
        sent = (cur or {}).get("sent_t", cmd["t"])
        text = (f"MoveOrderCmd {cmd['order_id']} #{cmd['goal_id']}{upd}, 구간 {cur and cur['seq_id']}({sent:.1f} s 보냄) "
                f"{mode} → {cur and cur['end_node']} {ctrl}".rstrip())
        group = f"{role}:{mode}"
    elif kind == "RetreatCmd":
        text = f"RetreatCmd #{cmd['goal_id']}({cmd['t']:.1f} s) 뒤로 {cmd.get('distance_m', 0):.3f} m"
        group = f"{role}:retreat"
    else:
        text = f"DockCmd #{cmd['goal_id']}({cmd['t']:.1f} s) {cmd.get('dock_id')}"
        group = f"{role}:dock"
    res = cmd.get("result")
    if res:
        text += f"; 결과 {res['t']:.1f} s {'성공' if res['ok'] else res['reason']}"
        group += ":after"
    elif cmd.get("cancel_t") is not None:
        text += f"; 취소 {cmd['cancel_t']:.1f} s"
    return role, text, group, path


# ---- 한 판 ----

TF_AGE_MAX_S = 0.2  # odom→base_footprint가 t보다 이만큼 넘게 묵었으면 쓰지 않는다


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def bag_extras(bag, robot, t, sim_of):
    """t 직전의 /<로봇>/plan · plan_kept · costmap · odom→base_footprint(모두 메시지 header 시각, 시뮬 s)와
    t-1 ~ t+0.5 s의 cmd_vel. cmd_vel에는 header가 없어 sim_of(bag 벽시계 -> 시뮬 s, 참 자세 짝 사이 선형)로 시각을 단다."""
    import rosbag2_py
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    have = {m.name for m in reader.get_all_topics_and_types()}
    kinds = {"plan": NavPath, "plan_kept": NavPath, "cmd_vel": Twist, "tf": TFMessage,
             "local_costmap/costmap": OccupancyGrid, "global_costmap/costmap": OccupancyGrid}
    names = {f"/{robot}/{k}": k for k in kinds if f"/{robot}/{k}" in have}
    out = {"topics": sorted(n for n, k in names.items() if k != "tf"), "cmd_vel": [], "odom_base": None}
    if not names:
        return out
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(names)))
    while reader.has_next():
        topic, data, wall = reader.read_next()
        k = names[topic]
        if k == "cmd_vel":
            ts = sim_of(wall * 1e-9)
            if ts is not None and t - 1.0 <= ts <= t + 0.5:
                m = deserialize_message(data, Twist)
                out["cmd_vel"].append((round(ts, 3), round(m.linear.x, 4), round(m.angular.z, 3)))
            continue
        m = deserialize_message(data, kinds[k])
        if k == "tf":
            for tf in m.transforms:
                ts = stamp_s(tf.header)
                if (tf.header.frame_id.endswith("odom") and tf.child_frame_id.endswith("base_footprint")
                        and ts <= t and (out["odom_base"] is None or ts >= out["odom_base"]["t"])):
                    q, p = tf.transform.rotation, tf.transform.translation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    out["odom_base"] = {"t": ts, "pose": (p.x, p.y, yaw)}
            continue
        ts = stamp_s(m.header)
        if ts > t:
            continue
        if k.startswith("plan"):
            out[k] = {"t": round(ts, 2), "points": [(p.pose.position.x, p.pose.position.y) for p in m.poses]}
        else:
            info = m.info
            out[k] = {"t": round(ts, 2), "res": info.resolution, "ox": info.origin.position.x,
                      "oy": info.origin.position.y, "w": info.width, "h": info.height, "data": list(m.data),
                      "frame": m.header.frame_id}
    ob = out["odom_base"]
    if ob is not None and t - ob["t"] > TF_AGE_MAX_S:
        out["odom_base"] = None
    return out


def sim_clock(bag):
    """bag 시각(벽시계) -> 시뮬 s. 참 자세 메시지의 (받은 시각, header 시각) 짝을 잇는다."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    have = {m.name for m in reader.get_all_topics_and_types()}
    topic = next((f"/{n}/sim/truth" for n in gz.ROBOTS if f"/{n}/sim/truth" in have), None)
    if topic is None:
        return lambda s: None
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    pairs = []
    while reader.has_next():
        _, data, stamp = reader.read_next()
        h = deserialize_message(data, Odometry).header.stamp
        pairs.append((stamp * 1e-9, h.sec + h.nanosec * 1e-9))
    return lambda s: clock_map(pairs, s)


PAIR_GAP_MAX_S = 0.5  # 참 자세 짝 사이 벽시계 간격이 이보다 길면(시뮬이 멎었거나 기록이 빔) 시각을 모른다고 한다


def clock_map(pairs, s, gap_max=PAIR_GAP_MAX_S):
    """(벽 s, 시뮬 s) 짝 목록에서 벽 시각 s의 시뮬 시각. 앞뒤 두 짝 사이를 선형으로 잇고, 짝 범위 밖이거나
    두 짝 사이가 gap_max를 넘으면 None(시뮬과 벽시계의 빠르기가 달라도 짝 사이만큼만 틀린다)."""
    if not pairs:
        return None
    walls = [p[0] for p in pairs]
    i = bisect.bisect_right(walls, s) - 1
    if i < 0 or (i == len(pairs) - 1 and s > walls[i]):
        return None
    if s == walls[i]:
        return pairs[i][1]
    (w0, t0), (w1, t1) = pairs[i], pairs[i + 1]
    if w1 - w0 > gap_max:
        return None
    return t0 + (t1 - t0) * (s - w0) / (w1 - w0)


def describe(run: Path, with_bag_extras=True) -> dict:
    rec = gz.record(run / "fleet_record.jsonl")
    cleaners = set(rec[0].get("cleaners") or [])
    tr = gz.truth(run / "bag")
    samples = list(shelf_samples(tr, gz.SITE.shelves))
    counts = {n: len(tr.get(n) or []) for n in gz.ROBOTS}
    row = {"run": run.name, "path": str(run), "truth_samples": counts,
           "meta": (run / "run_meta.txt").read_text(encoding="utf-8").splitlines()[:1]
           if (run / "run_meta.txt").exists() else []}
    best = min_sample(samples)
    row["groups"] = group_min(samples, rec, cleaners)
    if best is None:
        row["moment"] = None
        return row
    t, robot, k, gap, pose = best
    shelf = gz.SITE.shelves[k]
    poly = gz.body(*pose)
    _, body_pt, shelf_pt = closest_pair(poly, shelf)
    local = to_body(body_pt, pose)
    act = activity_at(rec, robot, t)
    role, text, group, cmd_path = cmd_summary(act, cleaners, robot)
    motion = truth_motion(tr[robot], t)
    st = act["state"]
    m = {"t": round(t, 2), "gap_m": round(gap, 4), "robot": robot, "role": role,
         "shelf": k, "shelf_name": shelf_name(k, shelf), "face": face_of(shelf_pt, shelf),
         "shelf_point": [round(v, 4) for v in shelf_pt], "body_point_local": [round(v, 4) for v in local],
         "body_part": body_part(local), "truth_pose": [round(v, 4) for v in pose],
         "activity": text, "group": group, "state": st and st["state"],
         "cmd_t": (current_seg(act["cmd"], act["done_seq"]) or {}).get("sent_t", (act["cmd"] or {}).get("t")),
         "reported_pose": st and [round(st["x"], 4), round(st["y"], 4), round(st["yaw"], 4)],
         "reported_minus_truth_m": st and round(math.dist((st["x"], st["y"]), pose[:2]), 4),
         "clean_events": act["clean_events"], "truth_motion": motion, "motion": motion_kind(motion),
         "under_2cm_span": under_span(samples, robot, k, t)}
    if m["under_2cm_span"]:
        m["under_2cm_span"] = [round(v, 2) for v in m["under_2cm_span"]]
    m["cmd_path"] = {"source": "fleet_record " + (act["cmd"] or {}).get("out", "-"),
                     "points": [[round(v, 4) for v in p[:2]] for p in cmd_path],
                     "to_shelf_m": r4(polyline_rect_gap(cmd_path, shelf)),
                     "truth_off_m": r4(point_polyline(pose[:2], cmd_path))}
    if with_bag_extras:
        ex = bag_extras(run / "bag", robot, t, sim_clock(run / "bag"))
        m["bag_topics_for_robot"] = ex["topics"]
        m["cmd_vel"] = ex["cmd_vel"]
        for k2 in ("plan", "plan_kept"):
            p = ex.get(k2)
            m[k2] = p and {"t": p["t"], "n": len(p["points"]), "to_shelf_m": r4(polyline_rect_gap(p["points"], shelf)),
                           "truth_off_m": r4(point_polyline(pose[:2], p["points"]))}
        ob = ex["odom_base"]
        m["odom_base"] = ob and {"t": round(ob["t"], 3), "pose": [round(v, 4) for v in ob["pose"]]}
        tf_truth = ob and pose_at(tr[robot], ob["t"])
        for k2 in ("local_costmap/costmap", "global_costmap/costmap"):
            g = ex.get(k2)
            m[k2] = g and {"t": g["t"], "res": round(g["res"], 4), "t_minus_grid_s": round(t - g["t"], 2),
                           "t_minus_tf_s": round(t - ob["t"], 3) if ob and g["frame"].endswith("odom") else None,
                           **costmap_cells(g, shelf_pt, pose, ob and ob["pose"], tf_truth)}
    row["moment"] = m
    return row


def r4(v):
    return None if v is None else round(v, 4)


def group_min(samples, rec, cleaners):
    """'진열대 면 | 역할:하던 일' 갈래마다 최소 틈과 그 시각 · 로봇(같은 값이면 먼저 온 것). 표본은 시각 순이어야 한다."""
    tk, out = Tracker(rec), {}
    for t, robot, k, gap, pose in samples:
        tk.advance(t)
        shelf = gz.SITE.shelves[k]
        _, _, q = closest_pair(gz.body(*pose), shelf)
        _, _, group, _ = cmd_summary(tk.get(robot, t), cleaners, robot)
        key = f"{shelf_name(k, shelf)} {face_of(q, shelf)} | {group}"
        if key not in out or gap < out[key]["raw"]:
            out[key] = {"raw": gap, "gap_m": round(gap, 4), "t": round(t, 2), "robot": robot}
    for v in out.values():
        del v["raw"]
    return out


# ---- 표 ----

def fmt(v, nd=4):
    return "-" if v is None else f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def table(rows) -> str:
    head = ("| 판 | 최소 틈 m · 시각 s | 로봇(역할) | 진열대 · 면 | 몸에서 가까운 점(로봇 좌표 m) | 하던 일(fleet_record) "
            "| 상태 · 움직임(참 자세 v m/s, w rad/s) | 2 cm 아래 구간 s | 관제가 받은 위치 - 참 자세 m "
            "| 계획 선(출처, 시각) → 그 진열대 m · 참 중심의 선 이탈 m | costmap 칸 값(진열대 점 · 로봇 중심) |\n"
            "|---|---|---|---|---|---|---|---|---|---|---|")
    lines = [head]
    for r in rows:
        m = r["moment"]
        if m is None:
            why = ("pode1 참 자세 없음: 원본 gaps()처럼 재지 않음(None)" if not r["truth_samples"].get("pode1")
                   else "진열대 0.15 m 안 표본 없음")
            lines.append(f"| {r['run']} | {why} | | | | | | | | | |")
            continue
        mo = m["truth_motion"] or {}
        plans = []
        for k in ("plan", "plan_kept"):
            p = m.get(k)
            if p:
                old = " 이 명령 전" if m.get("cmd_t") is not None and p["t"] < m["cmd_t"] else ""
                plans.append(f"/{m['robot']}/{k}({p['t']} s{old}, 점 {p['n']}) → {fmt(p['to_shelf_m'])} "
                             f"· {fmt(p['truth_off_m'])}")
        cp = m["cmd_path"]
        if cp["points"]:
            plans.append(f"{cp['source']} 경로(점 {len(cp['points'])}) → {fmt(cp['to_shelf_m'])} · {fmt(cp['truth_off_m'])}")
        costs = []
        for k in ("local_costmap/costmap", "global_costmap/costmap"):
            g = m.get(k)
            if not g:
                continue
            ages = f"격자 t-{g.get('t_minus_grid_s')} s" + (f", tf t-{g['t_minus_tf_s']} s" if g.get("t_minus_tf_s") is not None else "")
            head = f"{k.split('/')[0]}({g['t']} s, {g['res']} m, {g['frame']} 틀, {ages})"
            if g.get("why"):
                costs.append(f"{head}: {g['why']}, 못 읽음")
            else:
                costs.append(f"{head} {g['at_shelf_point']} · {g['at_robot_centre']}")
        if "bag_topics_for_robot" in m and not costs:
            costs.append(f"bag에 /{m['robot']}의 costmap 토픽 없음")
        span = m["under_2cm_span"]
        lines.append(
            f"| {r['run']} "
            f"| {m['gap_m']} · {m['t']} | {m['robot']}({m['role']}) | {m['shelf_name']} {m['face']} "
            f"| {m['body_part']} ({m['body_point_local'][0]}, {m['body_point_local'][1]}) | {m['activity']} "
            f"| {m['state']} · {m['motion']} ({mo.get('v_mps')}, {mo.get('w_rps')}) "
            f"| {'-' if not span else f'{span[0]} ~ {span[1]}'} | {fmt(m['reported_minus_truth_m'])} "
            f"| {'; '.join(plans) or '없음'} | {'; '.join(costs) or '-'} |")
    return "\n".join(lines)


def group_table(rows) -> str:
    """판마다 최소 순간의 갈래(진열대 · 면 | 역할:하던 일)를 모아, 그 갈래의 최소 틈을 모든 판에서 적는다.
    같은 자리 · 같은 역할의 다른 일 갈래(어느 판에서든 나온 것)도 그 아래에 적는다."""
    keys, places = [], []
    for r in rows:
        m = r["moment"]
        if m:
            key = f"{m['shelf_name']} {m['face']} | {m['group']}"
            if key not in keys:
                keys.append(key)
                places.append(f"{m['shelf_name']} {m['face']} | {m['role']}:")
    for place in places:
        for key in sorted({k for r in rows for k in r["groups"] if k.startswith(place)}):
            if key not in keys:
                keys.append(key)
    head = "| 갈래(진열대 · 면 \\| 역할:하던 일) | " + " | ".join(r["run"] for r in rows) + " |"
    lines = [head, "|---|" + "---|" * len(rows)]
    for key in keys:
        cells = []
        for r in rows:
            g = r["groups"].get(key)
            cells.append("-" if g is None else f"{g['gap_m']} ({g['t']} s, {g['robot']})")
        lines.append(f"| {key.replace('|', chr(92) + '|')} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def run_labels(paths):
    """판 이름. 겹치는 판끼리는 겹치지 않을 때까지 위 폴더 이름을 붙인다(ngc1211/h4/1_on, ngc1211_h4re/h4/1_on)."""
    paths = [Path(p) for p in paths]
    depth = [1] * len(paths)
    while True:
        labels = ["/".join(p.parts[-d:]) for p, d in zip(paths, depth)]
        clash = [i for i, s in enumerate(labels) if labels.count(s) > 1 and depth[i] < len(paths[i].parts)]
        if not clash:
            return labels
        for i in clash:
            depth[i] += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path, help="판 폴더, 또는 앞서 --json으로 낸 json(판 하나씩 돌린 결과 합치기)")
    ap.add_argument("--md", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    rows = []
    for run in a.runs:
        if run.suffix == ".json":
            rows += json.loads(run.read_text(encoding="utf-8"))
            continue
        rows.append(describe(run))
        print(json.dumps({k: v for k, v in rows[-1].items() if k != "groups"}, ensure_ascii=False))
    for row, label in zip(rows, run_labels([row["path"] for row in rows])):
        row["run"] = label
    text = table(rows) + "\n\n" + group_table(rows) + "\n"
    print(text)
    if a.md:
        a.md.write_text(text, encoding="utf-8")
    if a.json:
        a.json.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
