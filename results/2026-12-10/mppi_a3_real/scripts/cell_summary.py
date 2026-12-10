#!/usr/bin/env python3
"""A3 실물 칸 하나의 구간별 요약(criteria.md 정의 그대로). 판정(통과 · 미달)은 내지 않는다.
  source /opt/ros/jazzy/setup.bash
  python3 cell_summary.py --legs runs/legs_<TAG>.csv --bag robot/<TAG> [--cell mppi_navfn] [--csv out.csv]
시각은 모두 bag 수신 시각(로봇 시계, 초).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
import sys
from pathlib import Path

# ---- 고정 값(run_a3.sh · criteria.md) ----
PTS = {"P-1": (0.12, 0.10), "O_OUT": (0.18, 0.62), "E-3": (0.64, 0.24), "Q2": (1.66, 0.15)}
CART = (0.799, 0.919, 0.264, 0.364)  # x0 x1 y0 y1
BAND = (0.0, 0.364)  # 남쪽 띠 y
FOOTPRINT = [[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049],
             [-0.071, 0.042], [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042], [-0.049, -0.049],
             [-0.029, -0.056], [0.029, -0.056], [0.036, -0.031], [0.040, -0.021]]
XY_TOL = 0.10
TURN_WZ = 0.3
STALL_S, STALL_M = 10.0, 0.05
EARLY_M = 0.05
SWITCH_VERDICTS = {"blocked", "shorter", "silent", "off"}
JUDGED = ("trip", "cart")
TERMINAL = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
UNK = "모름"

# ---- handoff_classify.py(v2 브랜치)에서 옮김 ----
GRID_DT = 0.05
WINDOW = 1.5
GRID_N = int(round(WINDOW / GRID_DT)) + 1
JOIN = 0.15
SAMPLE = 0.15
EPS = 1e-9
# 구간 기록이 끊겼다고 볼 틈(s): odom, map→odom, cmd_vel
ODOM_GAP_S, MAP_GAP_S, CMD_GAP_S = 0.5, 2.0, 3.0
STARTED = {1, 2}  # ACCEPTED, EXECUTING


def sign(x: float) -> int:
    return 1 if x > 0 else (-1 if x < 0 else 0)


def is_rot(v: float, w: float) -> bool:
    return v == 0.0 and w != 0.0


def rot_pieces(cmd: list) -> list[tuple[int, int]]:
    out, i = [], 0
    while i < len(cmd):
        if not is_rot(cmd[i][1], cmd[i][2]):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and is_rot(cmd[j + 1][1], cmd[j + 1][2]) and cmd[j + 1][0] - cmd[j][0] < JOIN:
            j += 1
        out.append((i, j))
        i = j + 1
    return out


def find_handoffs(cmd: list) -> list[float]:
    """넘김 시각 목록(회전 조각 뒤 첫 v != 0 명령, 다음 회전 조각보다 앞일 때만)."""
    pieces = rot_pieces(cmd)
    out = []
    for p, (_, j) in enumerate(pieces):
        k = next((q for q in range(j + 1, len(cmd)) if cmd[q][1] != 0.0), None)
        if k is None or (p + 1 < len(pieces) and pieces[p + 1][0] < k):
            continue
        out.append(cmd[k][0])
    return out


def overshoot_size(e: list[float]) -> float:
    s0 = sign(e[0])
    return max((abs(x) for x in e if s0 and sign(x) == -s0), default=0.0)


def shim_angle(path: list, pose: tuple[float, float, float]) -> float:
    start, pt = path[0], path[-1]
    for p in path[1:]:
        if math.hypot(p[0] - start[0], p[1] - start[1]) >= SAMPLE:
            pt = p
            break
    dx, dy = pt[0] - pose[0], pt[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return math.atan2(-s * dx + c * dy, c * dx + s * dy)


# ---- metrics.py time_split(v2)에서 turn_s만 ----
def turn_s(cmd: list, t0: float, t1: float, turn_wz: float = TURN_WZ) -> float:
    first = next((c[0] for c in cmd if abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3), t1)
    out = 0.0
    for a, b in zip(cmd, cmd[1:]):
        if a[0] < first:
            continue
        if abs(a[1]) < 0.005 and abs(a[2]) >= turn_wz:
            out += b[0] - a[0]
    if cmd and cmd[-1][0] >= first and t1 > cmd[-1][0]:
        last = cmd[-1]
        if abs(last[1]) < 0.005 and abs(last[2]) >= turn_wz:
            out += t1 - last[0]
    return out


# ---- shim_metrics.py stall_far(v2)에서 옮김 ----
def stall_far(truth: list, goal_xy, window_s: float = STALL_S, move_m: float = STALL_M,
              far_m: float = XY_TOL) -> tuple[int, float]:
    count, longest, i = 0, 0.0, 0
    while i < len(truth):
        j = i
        while j < len(truth) and truth[j][0] - truth[i][0] < window_s:
            j += 1
        if j >= len(truth):
            break
        seg = truth[i:j + 1]
        still = max(math.dist(truth[i][1:3], p[1:3]) for p in seg) < move_m
        far = min(math.dist(p[1:3], goal_xy) for p in seg) > far_m
        if still and far:
            count += 1
            k = j
            while k + 1 < len(truth) and math.dist(truth[i][1:3], truth[k + 1][1:3]) < move_m:
                k += 1
            longest = max(longest, truth[k][0] - truth[i][0])
            i = k + 1
        else:
            i += 1
    return count, longest


# ---- keeper 길 바꿈 ----
def keeper_switches(decisions: list, t0: float, t1: float, track: list) -> list[dict]:
    """decisions [(t, dict)], track [(t, x, y)] 구간 자세. 출발 직후 = 출발 자리에서 0.05 m 넘게 움직이기 전."""
    t_move = None
    if track:
        x0, y0 = track[0][1], track[0][2]
        t_move = next((t for t, x, y in track if math.hypot(x - x0, y - y0) > EARLY_M), None)
    out = []
    for t, d in decisions:
        if not (t0 <= t <= t1) or not d.get("took_new") or d.get("verdict") not in SWITCH_VERDICTS:
            continue
        out.append({"verdict": d.get("verdict"), "why": d.get("why", ""), "after_s": t - t0,
                    "early": t_move is None or t < t_move})
    return out


# ---- 몸 다각형 ↔ 카트 사각형 거리 ----
def place(poly: list, pose) -> list[tuple[float, float]]:
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in poly]


def _seg_pt(p, a, b) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def _cross(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _seg_hit(a, b, c, d) -> bool:
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    return d1 * d2 < 0 and d3 * d4 < 0


def _inside(p, poly) -> bool:
    hit = False
    for a, b in zip(poly, poly[1:] + poly[:1]):
        if (a[1] > p[1]) != (b[1] > p[1]):
            if p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
                hit = not hit
    return hit


def poly_rect_dist(poly: list, rect=CART) -> float:
    x0, x1, y0, y1 = rect
    r = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    if any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in poly) or any(_inside(q, poly) for q in r):
        return 0.0
    pe = list(zip(poly, poly[1:] + poly[:1]))
    re = list(zip(r, r[1:] + r[:1]))
    if any(_seg_hit(a, b, c, d) for a, b in pe for c, d in re):
        return 0.0
    return min(min(_seg_pt(p, c, d) for p in poly for c, d in re),
               min(_seg_pt(q, a, b) for q in r for a, b in pe))


# ---- 카트 옆 통과 ----
def side_pass(track: list, xr=(CART[0], CART[1]), band=BAND) -> tuple[bool, str]:
    """track [(t, x, y)]. 첫 횡단(한쪽에서 들어와 반대쪽으로 나감)의 표본이 모두 남쪽 띠 안인가."""
    lo, hi = xr
    inb = lambda p: band[0] <= p[2] <= band[1]  # noqa: E731
    side = lambda p: -1 if p[1] < lo else (1 if p[1] > hi else 0)  # noqa: E731
    i = 0
    while i < len(track):
        s0 = side(track[i])
        if s0 == 0:
            i += 1
            continue
        j = i + 1
        if j >= len(track):
            break
        if side(track[j]) == -s0:  # x 범위를 건너뜀
            if inb(track[i]) and inb(track[j]):
                return True, "통과(건너뜀 표본 둘 띠 안)"
            return False, "건너뛴 표본이 띠 밖"
        if side(track[j]) == s0:
            i = j
            continue
        k = j
        while k < len(track) and side(track[k]) == 0:
            k += 1
        cross = track[j:k]
        if k >= len(track):
            where = "남쪽" if all(inb(p) for p in cross) else "가운데"
            return False, f"범위 안에서 끝남({where} 통로)"
        if side(track[k]) == s0:
            i = k
            continue
        if all(inb(p) for p in cross):
            return True, "통과"
        return False, "횡단 표본이 띠 밖"
    return False, "x 범위를 지나지 않음"


def gap_reason(ts: list, t0: float, t1: float, gap: float):
    """[t0, t1] 안 표본이 창 시작 · 끝과 서로 사이를 틈 gap 안으로 덮으면 None, 아니면 까닭."""
    w = ts[bisect.bisect_left(ts, t0):bisect.bisect_right(ts, t1)]
    if not w:
        return "창 안 표본 없음"
    big = max(b - a for a, b in zip([t0] + w, w + [t1]))
    return f"표본 틈 {big:.1f} s" if big > gap else None


# ---- 구간 창 ----
def goal_windows(status_msgs: list) -> list[dict]:
    """status_msgs [(t, [(uuid, status)])] → goal마다 처음 보인 시각부터 끝 상태까지.
    처음 본 상태가 시작(ACCEPTED · EXECUTING)이 아니면 ok가 거짓(창 모름)."""
    goals: dict[bytes, dict] = {}
    for t, lst in status_msgs:
        for uid, st in lst:
            g = goals.setdefault(uid, {"t0": t, "t1": None, "status": None, "ok": st in STARTED})
            if g["t1"] is None and st in TERMINAL:
                g["t1"], g["status"] = t, TERMINAL[st]
    return sorted(goals.values(), key=lambda g: g["t0"])


def map_legs(goals: list, rows: list) -> list[tuple[dict, dict]]:
    if len(goals) != len(rows):
        raise ValueError(f"bag goal 수 {len(goals)} ≠ legs CSV 줄 수 {len(rows)}. 짝짓지 않는다")
    return list(zip(rows, goals))


def read_legs(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        lines = [ln for ln in f if ln.strip()]
    head = "tag,idx,cell,planner,ctl,kind,from,to,cli_s,status,compute_ms".split(",")
    if lines and lines[0].startswith("tag,"):
        lines = lines[1:]
    return [dict(zip(head, r)) for r in csv.reader(lines)]


# ---- bag ----
def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _frame(name: str) -> str:
    return name.strip("/").split("/")[-1]


def read_bag(path: Path, want: set[str]) -> tuple[dict[str, list], set[str]]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    have = set(types)
    sel = sorted(want & have)
    r.set_filter(rosbag2_py.StorageFilter(topics=sel))
    out: dict[str, list] = {k: [] for k in want}
    cls = {k: get_message(types[k]) for k in sel}
    while r.has_next():
        topic, data, stamp = r.read_next()
        if topic in cls:
            out[topic].append((stamp * 1e-9, deserialize_message(data, cls[topic])))
    return out, have


class Poses:
    """map→base = (tf map→odom 직전 값) ∘ (odom 토픽 선형 보간)."""

    def __init__(self, odom: list, tf: list):
        self.ot = [t for t, _ in odom]
        self.ox = [m.pose.pose.position.x for _, m in odom]
        self.oy = [m.pose.pose.position.y for _, m in odom]
        yaws, prev = [], None
        for _, m in odom:  # 풀어 둔 yaw
            a = _yaw(m.pose.pose.orientation)
            if prev is not None:
                a = prev + _wrap(a - prev)
            yaws.append(a)
            prev = a
        self.oyaw = yaws
        mo = []
        for t, m in tf:
            for x in m.transforms:
                if _frame(x.header.frame_id) == "map" and _frame(x.child_frame_id) == "odom":
                    tr = x.transform
                    mo.append((t, tr.translation.x, tr.translation.y, _yaw(tr.rotation)))
        mo.sort(key=lambda a: a[0])
        self.mo, self.mt = mo, [a[0] for a in mo]

    def ok(self) -> bool:
        return bool(self.ot) and bool(self.mo)

    def _interp(self, t: float, ys: list) -> float:
        i = bisect.bisect_right(self.ot, t)
        if i <= 0:
            return ys[0]
        if i >= len(self.ot):
            return ys[-1]
        t0, t1 = self.ot[i - 1], self.ot[i]
        u = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return ys[i - 1] + u * (ys[i] - ys[i - 1])

    def map_pose(self, t: float) -> tuple[float, float, float]:
        i = max(0, bisect.bisect_right(self.mt, t) - 1)
        _, mx, my, myaw = self.mo[i]
        x, y, th = self._interp(t, self.ox), self._interp(t, self.oy), self._interp(t, self.oyaw)
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + c * x - s * y, my + s * x + c * y, _wrap(myaw + th)

    def track(self, t0: float, t1: float) -> list[tuple[float, float, float, float]]:
        """[t0, t1] 안 odom 시각마다 (t, x, y, yaw), 양 끝 포함."""
        ts = [t0] + [t for t in self.ot[bisect.bisect_left(self.ot, t0):bisect.bisect_right(self.ot, t1)]] + [t1]
        return [(t, *self.map_pose(t)) for t in ts]


def leg_overshoots(hand_t: list, t0: float, t1: float, t_last: float, kept: list, P: Poses,
                   cmd_t: list = (), pose_cover=None) -> list[float]:
    """구간 창 안 넘김마다 overshoot_size(rad). 창 1.5 s가 bag 끝을 넘거나 경로가 없으면 뺀다.
    경로는 격자와 창 안 cmd 시각 모두에서 있어야 한다(원본과 같음)."""
    kt = [t for t, _ in kept]

    def has_path(t):
        q = bisect.bisect_right(kt, t) - 1
        return q >= 0 and len(kept[q][1]) >= 2

    out = []
    for th in hand_t:
        if not (t0 <= th <= t1) or th + WINDOW > t_last:
            continue
        if not all(has_path(t) for t in cmd_t if th <= t <= th + WINDOW + EPS):
            continue
        # 넘김 창(구간 끝을 넘을 수 있음)에도 자세가 끊기지 않아야 한다
        if pose_cover is not None and pose_cover(th, th + WINDOW):
            continue
        e = []
        for k in range(GRID_N):
            t = th + k * GRID_DT
            q = bisect.bisect_right(kt, t) - 1
            if q < 0 or len(kept[q][1]) < 2:
                e = None
                break
            e.append(shim_angle(kept[q][1], P.map_pose(t)))
        if e is not None:
            out.append(overshoot_size(e))
    return out


def summarize(legs_csv: Path, bag: Path, cell: str, ns: str = "/pode2") -> tuple[list[dict], list[str]]:
    T = {k: f"{ns}/{k}" for k in ("odom", "tf", "cmd_vel", "plan_kept", "plan_keep/decision",
                                  "navigate_to_pose/_action/status")}
    data, have = read_bag(bag, set(T.values()))
    notes = []
    miss = {k for k, v in T.items() if v not in have}
    if "navigate_to_pose/_action/status" in miss:
        raise SystemExit(f"오류: {T['navigate_to_pose/_action/status']}가 bag에 없어 구간 창을 만들 수 없다")
    for k in sorted(miss):
        notes.append(f"bag에 {T[k]} 없음")
    status = [(t, [(bytes(s.goal_info.goal_id.uuid), s.status) for s in m.status_list])
              for t, m in data[T["navigate_to_pose/_action/status"]]]
    rows = read_legs(legs_csv)
    pairs = map_legs(goal_windows(status), rows)
    P = Poses(data[T["odom"]], data[T["tf"]]) if not ({"odom", "tf"} & miss) else None
    if P is not None and not P.ok():
        notes.append(f"{T['tf']}에 map→odom 없음 또는 odom 비어 있음")
        P = None
    pose_why = None if P else f"{T['odom']} · {T['tf']} map→odom"
    cmd = [(t, m.linear.x, m.angular.z) for t, m in data[T["cmd_vel"]]] if "cmd_vel" not in miss else None
    kept = None
    if "plan_kept" not in miss:
        kept = [(t, [(p.pose.position.x, p.pose.position.y) for p in m.poses]) for t, m in data[T["plan_kept"]]]
    dec = None
    if "plan_keep/decision" not in miss:
        dec = []
        for t, m in data[T["plan_keep/decision"]]:
            try:
                dec.append((t, json.loads(m.data)))
            except ValueError:
                notes.append(f"keeper 판단 JSON 못 읽음: {m.data[:60]!r}")
    hand = find_handoffs(cmd) if cmd else []
    cmd_t = [c[0] for c in cmd] if cmd else []
    t_last = min(cmd[-1][0], P.ot[-1]) if (cmd and P) else 0.0
    out = []
    for r, g in pairs:
        if r["cell"] != cell:
            continue
        t0, t1 = g["t0"], g["t1"]
        goal = PTS[r["to"]]
        o = {"idx": r["idx"], "kind": r["kind"], "ctl": r["ctl"], "from": r["from"], "to": r["to"],
             "status": r["status"], "bag_status": g["status"] or "끝 없음", "t0": t0, "t1": t1, "why": []}
        if not g["ok"]:
            o["why"].append("bag에 시작 상태 없음(창 모름)")
            out.append(o)
            continue
        if t1 is None:
            o["why"].append("bag에 끝 상태 없음")
            t1 = g["t1"] = (P.ot[-1] if P else t0)
        cover = None
        if P:
            cover = gap_reason(P.ot, t0, t1, ODOM_GAP_S) or gap_reason(P.mt, t0, t1, MAP_GAP_S)
        tr = P.track(t0, t1) if (P and cover is None) else None
        if tr:
            ex, ey = tr[-1][1], tr[-1][2]
            o["end_d"] = math.hypot(ex - goal[0], ey - goal[1])
            o["success"] = r["status"] == "SUCCEEDED" and g["status"] == "SUCCEEDED" and o["end_d"] <= XY_TOL
            n, longest = stall_far([(t, x, y) for t, x, y, _ in tr], goal)
            o["stall"], o["stall_s"] = n > 0, longest
            o["cart_d"] = min(poly_rect_dist(place(FOOTPRINT, (x, y, a))) for _, x, y, a in tr)
            if r["kind"] == "cart":
                o["side_pass"], o["side_why"] = side_pass([(t, x, y) for t, x, y, _ in tr])
        else:
            o["why"].append(f"자세 모름({pose_why or cover})")
        cmd_cover = gap_reason(cmd_t, t0, t1, CMD_GAP_S) if cmd is not None else T["cmd_vel"]
        if cmd_cover is None:
            o["turn_s"] = turn_s([c for c in cmd if t0 <= c[0] <= t1], t0, t1)
        else:
            o["why"].append(f"turn_s 모름({cmd_cover})")
        if cmd_cover is None and kept is not None and tr:
            o["ov"] = leg_overshoots(hand, t0, t1, t_last, kept, P, cmd_t,
                                     lambda a, b: gap_reason(P.ot, a, b, ODOM_GAP_S) or gap_reason(P.mt, a, b, MAP_GAP_S))
        else:
            o["why"].append(f"넘김 모름({T['cmd_vel']} · {T['plan_kept']} · 자세)")
        if dec is not None and tr:
            o["switches"] = keeper_switches(dec, t0, t1, [(t, x, y) for t, x, y, _ in tr])
        else:
            o["why"].append(f"keeper 모름({T['plan_keep/decision']}{'' if tr else ' · 자세'})")
        out.append(o)
    return out, notes


# ---- 출력 ----
def f2(v, n=2, unit=""):
    return UNK if v is None else f"{v:.{n}f}{unit}"


def leg_cells(o: dict) -> list[str]:
    ov = o.get("ov")
    sw = o.get("switches")
    sp = UNK if o["kind"] == "cart" and "side_pass" not in o else (
        "" if o["kind"] != "cart" else ("예" if o["side_pass"] else f"아니오({o['side_why']})"))
    return [o["idx"], o["kind"], f"{o['from']}→{o['to']}", o["ctl"], f"{o['status']}/{o['bag_status']}",
            f2(o.get("end_d"), 3), UNK if "success" not in o else ("예" if o["success"] else "아니오"),
            f2(o.get("turn_s"), 1), UNK if "stall" not in o else ("예" if o["stall"] else "아니오"),
            UNK if ov is None else (f"{math.degrees(statistics.fmean(ov)):.1f}° ({len(ov)})" if ov else "잰 넘김 0"),
            UNK if sw is None else f"{len(sw)} ({sum(s['early'] for s in sw)})",
            f2(o.get("cart_d"), 3), sp]


HEAD = ["idx", "kind", "구간", "controller", "상태 CSV/bag", "끝 거리 m", "성공", "turn_s", "10 s 멈춤",
        "지나침 평균 (잰 수)", "keeper 바꿈 (출발 직후)", "카트 최소 거리 m", "카트 옆 통과"]


def scene(legs: list[dict], kind: str) -> list[str]:
    L = [o for o in legs if o["kind"] == kind]
    if not L:
        return [kind, "0", "", "", "", "", ""]
    succ = UNK if any("success" not in o for o in L) else str(sum(o["success"] for o in L))
    ts = UNK if any("turn_s" not in o for o in L) else f"{statistics.fmean(o['turn_s'] for o in L):.2f}"
    st = UNK if any("stall" not in o for o in L) else str(sum(o["stall"] for o in L))
    if any(o.get("ov") is None for o in L):
        ov = UNK
    else:
        allv = [v for o in L for v in o["ov"]]
        ov = f"{math.degrees(statistics.fmean(allv)):.1f}° ({len(allv)})" if allv else f"{UNK} (0)"
    if any(o.get("switches") is None for o in L):
        sw = UNK
    else:
        s = [x for o in L for x in o["switches"]]
        sw = f"{len(s)} / {sum(x['early'] for x in s)}"
    return [kind, str(len(L)), f"{succ}/{len(L)}", ts, st, ov, sw]


def render(legs: list[dict], notes: list[str], cell: str) -> str:
    # 돌아오는 구간 controller: 기본 RPP, RETURN=same이면 칸 controller
    rets = ", ".join(sorted({o["ctl"] for o in legs if o["kind"] == "return"})) or "없음"
    out = [f"## 칸 {cell} 구간별 요약", ""]
    out += ["| " + " | ".join(HEAD) + " |", "|" + "---|" * len(HEAD)]
    out += ["| " + " | ".join(leg_cells(o)) + " |" for o in legs]
    out += ["", "- 끝 거리 · 멈춤 · 카트 거리 · 옆 통과는 AMCL 자세(tf map→odom ∘ odom)다. 지나침은 도(°)다.",
            f"- return(Q2 → E-3, {rets})은 판정 밖이다. 장면 합계에 넣지 않는다."]
    sw = [(o, s) for o in legs for s in (o.get("switches") or [])]
    if sw:
        out += ["", "### keeper 길 바꿈", ""]
        out += [f"- 구간 {o['idx']} {o['kind']} {o['from']}→{o['to']}: {s['verdict']} ({s['why']}), "
                f"goal 뒤 {s['after_s']:.1f} s{' **출발 직후**' if s['early'] else ''}" for o, s in sw]
    why = [(o, w) for o in legs for w in o["why"]]
    if why or notes:
        out += ["", "### 모르는 값 · 알림", ""]
        out += [f"- {n}" for n in notes]
        out += [f"- 구간 {o['idx']}: {w}" for o, w in why]
    sh = ["장면", "구간 수", "성공", "turn_s 평균", "10 s 멈춤 수", "지나침 평균 (잰 수)", "keeper 바꿈 합 / 출발 직후"]
    out += ["", "### 장면 합계", "", "| " + " | ".join(sh) + " |", "|" + "---|" * len(sh)]
    out += ["| " + " | ".join(scene(legs, k)) + " |" for k in JUDGED]
    out += ["", "- 4번(회전 대 RPP)과 5번은 여기서 판정하지 않는다. 평균만 적는다."]
    return "\n".join(out)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--legs", required=True, type=Path)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--cell", default="mppi_navfn")
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--csv")
    a = ap.parse_args(argv)
    try:
        legs, notes = summarize(a.legs, a.bag, a.cell, a.ns.rstrip("/"))
    except ValueError as e:
        raise SystemExit(f"오류: {e}") from None
    if not legs:
        notes.append(f"칸 {a.cell} 구간이 legs CSV에 없다")
    print(render(legs, notes, a.cell))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(HEAD + ["t0", "t1"])
            for o in legs:
                w.writerow(leg_cells(o) + [f"{o['t0']:.3f}", f"{o['t1']:.3f}"])


if __name__ == "__main__":
    main()
