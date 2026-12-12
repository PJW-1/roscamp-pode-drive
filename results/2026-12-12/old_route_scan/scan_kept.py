#!/usr/bin/env python3
"""Gazebo 판 기록에서 길 유지 노드(pode_plan_keep)가 지켜 둔 길을 돌려준 사건
("kept the route")을 모두 뽑는다(읽기만).

사건마다 로봇, 지켜 둔 길의 나이(초), 로봇에서 돌려준 길 첫 점까지 거리, 그 뒤 진열대 · 벽 ·
다른 로봇과의 최소 틈과 막힘 사건을 적는다. 나이와 첫 점은 bag에 무엇이 있느냐에 따라
세 방법 가운데 하나로 구한다(method 열).

  exact    bag에 /<로봇>/plan_kept와 /<로봇>/plan이 있다. 돌려준 길(plan_kept)이 끝부분으로
           그대로 들어 있는 가장 최근 /plan(planner가 그 길을 처음 낸 때)을 찾는다.
           나이 = 사건 시각 - 그 /plan 시각.
  rebuild  bag에 /<로봇>/plan만 있다. 사건 직전 요청 가운데 KEEP로 답하지 않은 가장 최근
           /plan을 지켜 둔 길로 보고, plan_keep 규칙(route.first_look: 새 길 첫 점에서 가장
           가까운 꼭짓점부터)으로 남은 길을 다시 만든다. 남은 길 길이를 로그의 kept 값과
           맞춰 본다(len_ok).
  log      bag에 그 로봇의 /plan이 없다. 나이 · 첫 점은 비운다. 대신 모든 사건에 로그만으로
           본 값(log_kind · leg_gap_s · same_target_prev_s, log_age 참고)을 적는다.
           첫 점 거리는 코드상 off_route_m 0.30 m에 꼭짓점 간격 절반을 더한 값 아래다.

시각: launch.log 줄의 시각과 bag 받은 시각은 모두 벽시계(epoch)다. 관제 사건(events.csv,
판 시작부터 초)은 같은 코드 · 내용의 fleet_manager 로그 줄에 차례로 맞춰 벽시계로 옮긴다.

쓰는 법(WSL, ROS 환경 · fleet_core 경로 필요):
  python3 scan_kept.py --out events.csv [--judge-dir DIR] RUN [RUN ...]
RUN은 launch.log가 있는 판 폴더이거나 launch 로그 파일 자체다(그 폴더의 bag/ · events.csv ·
fleet_record.jsonl은 있으면 쓴다).
"""

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path

# ---- 로그 줄 ----
LINE = re.compile(r"\[(?:DEBUG|INFO|WARN|ERROR|FATAL)\] \[(\d+\.\d+)\] \[([^\]]+)\]: (.*)")
KEPT = re.compile(r"kept the route: new plan ([\d.]+) m by another way, kept ([\d.]+) m")
CHANGED = re.compile(r"changed the route: new plan ([\d.]+) m, old ([\d.]+) m \((.*)\)")
ENDED = re.compile(r"goal ended: ([A-Z_]+)")

CHAIN_GAP_S = 1.6  # BT는 1 Hz로 다시 계획한다. 이 간격 안의 kept 줄은 한 사슬로 본다
KEEP_ANSWER_S = 0.5  # /plan 뒤 이 안에 kept 줄이 있으면 그 요청은 KEEP로 답한 것
OTHER_MARGIN_S = 1.0  # 다리 끝 보고(SEGMENT_DONE)가 다음 다리 첫 요청보다 늦게 찍힐 수 있는 여유
LEG_START_S = 2.0  # 사슬 첫 줄이 다리 시작 뒤 이 안이면 다리 첫 요청으로 본다
WINDOW_CAP_S = 30.0  # 사건 뒤 보는 구간 상한
LEN_TOL_M = 0.015  # 로그는 길이를 0.01 m로 반올림한다
BODY_STEP_M = 0.002
BLOCK_CODES = {
    "BLOCKED_WAIT",
    "GOAL_RETRY",
    "GOAL_ENDED_AT_TARGET",
    "CLEAN_LINE_SKIPPED",
    "CLEAN_HOME",
}
BAD_ENDS = {"ABORTED", "TIMEOUT", "HEARTBEAT_LOST", "FAILED", "REJECTED"}


def parse_log(path: Path) -> list:
    out = []
    with path.open(encoding="utf-8", errors="replace") as f:
        for raw in f:
            m = LINE.search(raw)
            if m:
                out.append((float(m.group(1)), m.group(2), m.group(3).rstrip()))
    return out


def robot_of(logger: str):
    head = logger.split(".", 1)[0]
    return head if re.fullmatch(r"pode\d+", head) else None


def keep_lines(lines) -> dict:
    """로봇별 [(t, 'kept'|'changed', new_m, old_m)] (시각 순)."""
    out = {}
    for t, logger, msg in lines:
        if not logger.endswith("plan_keep"):
            continue
        r = robot_of(logger)
        m = KEPT.match(msg)
        if m:
            out.setdefault(r, []).append((t, "kept", float(m.group(1)), float(m.group(2))))
            continue
        m = CHANGED.match(msg)
        if m:
            out.setdefault(r, []).append((t, "changed", float(m.group(1)), float(m.group(2))))
    for v in out.values():
        v.sort()
    return out


def goal_ends(lines) -> dict:
    """로봇별 [(t, status)]: pode_fsm 'goal ended'."""
    out = {}
    for t, logger, msg in lines:
        if logger.endswith("pode_fsm"):
            m = ENDED.match(msg)
            if m:
                out.setdefault(robot_of(logger), []).append((t, m.group(1)))
    return out


def _matched(rows, lines) -> list:
    """events.csv 줄을 fleet_manager 로그 줄에 차례로 맞춘다.
    -> [(t_wall, time_s, source, code, detail)]"""
    fleet = [(t, msg) for t, logger, msg in lines if logger == "fleet_manager"]
    out, j = [], 0
    for ts, source, code, detail in rows:
        want = f"{code} {detail}".rstrip() if detail else code
        k = j
        while k < len(fleet) and k < j + 400:
            if fleet[k][1] == want:
                out.append((fleet[k][0], ts, source, code, detail))
                j = k + 1
                break
            k += 1
    return out


def align_events(rows, lines) -> list:
    """events.csv 줄 [(time_s, source, code, detail)]에 벽시계를 붙인다.
    -> [(t_wall, source, code, detail)] (맞춘 줄만)."""
    return [(tw, s, c, d) for tw, _ts, s, c, d in _matched(rows, lines)]


def wall_to_csv(rows, lines):
    """벽시계 -> events.csv · robots.csv의 time_s(시뮬레이션 시각이라 실시간 비만큼 느리게 흐르고
    판 안에서도 바뀐다) 바꾸개. 맞춘 줄 사이를 구간별 직선으로 잇는다.
    time_s가 앞 줄보다 줄어드는 짝은 버린다. 맞춘 줄 범위 밖이면 None."""
    import bisect

    pairs = []
    for tw, ts, _s, _c, _d in sorted(_matched(rows, lines)):
        if not pairs or (ts >= pairs[-1][1] and tw > pairs[-1][0]):
            pairs.append((tw, ts))
    walls = [p[0] for p in pairs]

    def conv(t):
        if len(pairs) < 2 or t < walls[0] or t > walls[-1]:
            return None
        i = min(max(bisect.bisect_left(walls, t), 1), len(pairs) - 1)
        (w0, s0), (w1, s1) = pairs[i - 1], pairs[i]
        return s0 + (s1 - s0) * (t - w0) / (w1 - w0)

    return conv


def read_robots_csv(path: Path) -> dict:
    """robots.csv(time_s, robot, x, y, state; 0.5 s 표본) -> {robot: [(time_s, x, y)]}."""
    out = {}
    if not path.is_file():
        return out
    with path.open(encoding="utf-8", errors="replace") as f:
        for r in csv.DictReader(f):
            try:
                out.setdefault(r["robot"], []).append(
                    (float(r["time_s"]), float(r["x"]), float(r["y"]))
                )
            except (KeyError, ValueError):
                continue
    return out


def densify(points, n=5):
    """이웃한 위치 표본 사이에 n등분 점을 넣는다(표본 사이에서 가까워진 것을 놓치지 않게)."""
    out = list(points[:1])
    for a, b in zip(points, points[1:], strict=False):
        out += [
            (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(1, n + 1)
        ]
    return out


def circle_gaps(samples, geom):
    """방향 없는 위치 표본 [(x, y)] -> (진열대, 바깥 벽) 최소 틈. 몸을 발자국에 외접하는 원
    (중심 = 로봇 기준점, 반지름 = 발자국 꼭짓점 최대 거리)으로 본다. 틈 > 0이면 그 표본에서
    어느 방향이든 닿지 않았다. 틈 ≤ 0은 닿았다는 뜻이 아니다(방향을 몰라 판단 못 함)."""
    radius = max(math.hypot(x, y) for x, y in geom["footprint"])
    bx0, by0, bx1, by1 = geom["bounds"]
    shelf = wall = math.inf
    for x, y in samples:
        wall = min(wall, x - bx0, bx1 - x, y - by0, by1 - y)
        for x0, y0, x1, y1 in geom["shelves"]:
            dx = max(x0 - x, 0.0, x - x1)
            dy = max(y0 - y, 0.0, y - y1)
            d = math.hypot(dx, dy) if dx > 0 or dy > 0 else -min(x - x0, x1 - x, y - y0, y1 - y)
            shelf = min(shelf, d)
    if shelf == math.inf and wall == math.inf:
        return None, None
    return (
        None if shelf == math.inf else shelf - radius,
        None if wall == math.inf else wall - radius,
    )


def boundaries(robot, lines, events, cleaner) -> list:
    """로봇의 다리 경계가 될 수 있는 시각 [(t, 글)]: 관제 사건(events.csv, 출처가 그 로봇),
    pode_fsm의 goal ended 줄과 RECOVERING 드나듦 줄,
    fleet_manager 줄 가운데 청소 로봇이면 CLEAN_* 줄 모두와 이름이 든 줄,
    운반 로봇이면 이름이 든 줄 가운데 CLEAN_*이 아닌 줄(CLEAN_* 줄은 청소 로봇이 한 일을 적고,
    운반 로봇의 goal을 바꾸지 않는다). 넓게 잡는다(다리 첫 요청을 놓치지 않게)."""
    name = re.compile(rf"\b{robot}\b")
    out = [(t, f"{c} {d}") for t, s, c, d in events if s == robot]
    for t, logger, msg in lines:
        if logger == f"{robot}.pode_fsm" and (
            msg.startswith("goal ended") or (msg.startswith("state ") and "RECOVERING" in msg)
        ):
            # RECOVERING 드나듦: 양보 · 후진 뒤 같은 목표를 다시 보낼 수 있다
            # (pode_fsm yield_nav._nav_follow_again)
            out.append((t, msg))
        elif logger == "fleet_manager":
            if msg.startswith("CLEAN_"):
                if cleaner:
                    out.append((t, msg))
            elif name.search(msg):
                out.append((t, msg))
    return sorted(out)


def changed_bound(t_k, c0, changed_times, gap=CHAIN_GAP_S):
    """사슬 첫 줄 바로 앞(gap 안)에 changed 줄이 있으면 그 줄에서 사건까지 s, 없으면 None.
    changed는 새 계획을 지켜 둘 길로 넣고(node._choose가 new_path를 돌려주고 _remember),
    그 뒤 요청은 길을 더 새것으로만 바꾸므로 이 값은 나이의 위 한계다.
    gap=inf이면 사슬 앞 마지막 changed 줄을 쓴다(BT 요청 간격을 가정하지 않는 위 한계)."""
    before = [t for t in changed_times if t < c0 - 1e-9]
    if not before or c0 - max(before) > gap:
        return None
    return t_k - max(before)


NAV_DONE = re.compile(r"SEGMENT_DONE (pode\d+)-\d+ seq \d+ \(nav_goal\) to (\S+)")


def nav_ends(robot, lines) -> list:
    """운반 로봇의 Nav2 goal 다리 끝 [(t, 목표 이름)] (관제 로그 SEGMENT_DONE ... (nav_goal))."""
    out = []
    for t, logger, msg in lines:
        if logger == "fleet_manager":
            m = NAV_DONE.search(msg)
            if m and m.group(1) == robot:
                out.append((t, m.group(2)))
    return out


def log_age(t_k, c0, bounds, navs):
    """로그만으로 본 나이.
    -> (종류, 다리 경계에서 사슬 첫 줄까지 s, 같은 목표의 앞 Nav2 다리 끝부터 사건까지 s,
        그 사이 다른 목표의 Nav2 다리가 있었는지, 나이 위 한계 s)
    종류 leg_start: 사슬 첫 줄 앞 2 s 안에 다리 경계가 있다
    (그 goal의 첫 요청일 수 있어 옛 길일 수 있음).
    종류 mid_leg: 없다(BT가 쉬지 않고 1 Hz로 다시 계획했다면 나이는 사슬 길이 + 1.6 s 아래).
    나이 위 한계: 사건의 목표(사건 뒤 첫 Nav2 다리 끝의 목표)와 다른 목표로 간 Nav2 다리가
    사슬 첫 줄 앞에 끝났으면, 그 다리의 계획이 지켜 둔 길을 그 목표의 길로 바꿨으므로
    (route.first_look의 same_goal_m) 지금 목표의 지켜 둔 길은 그 뒤에 생겼다.
    위 한계 = 사건 - 그 다리 끝 + OTHER_MARGIN_S."""
    before = [t for t, _x in bounds if t <= c0 + 0.05]
    gap = (c0 - max(before)) if before else None
    kind = "leg_start" if gap is not None and gap <= LEG_START_S else "mid_leg"
    after = [(t, x) for t, x in navs if t >= t_k]
    target = after[0][1] if after else None
    same = prev_t = upper = None
    other = False
    if target is not None:
        prev = [(t, x) for t, x in navs if t < c0 - 0.05]
        same_prev = [t for t, x in prev if x == target]
        if same_prev:
            prev_t = max(same_prev)
            same = t_k - prev_t
            other = any(x != target and t > prev_t for t, x in prev)
        other_ends = [t for t, x in prev if x != target]
        if other_ends:
            upper = t_k - max(other_ends) + OTHER_MARGIN_S
    return kind, gap, same, other, upper


def read_events_csv(path: Path) -> list:
    if not path.is_file():
        return []
    with path.open(encoding="utf-8", errors="replace") as f:
        return [
            (float(r["time_s"]), r["source"], r["code"], r["detail"]) for r in csv.DictReader(f)
        ]


# ---- 꺾은선 ----
def length(pts) -> float:
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:], strict=False))


def nearest(pts, p) -> int:
    return min(range(len(pts)), key=lambda i: math.dist(pts[i], p))


def is_suffix(longer, shorter, tol=1e-6) -> bool:
    n = len(shorter)
    if n == 0 or len(longer) < n:
        return False
    tail = longer[-n:]
    return all(
        abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol
        for a, b in zip(tail, shorter, strict=True)
    )


def chain_start(kept_times, t_k, gap=CHAIN_GAP_S) -> float:
    """t_k로 끝나는 kept 줄 사슬(이웃 간격 ≤ gap)의 첫 시각."""
    ts = sorted(t for t in kept_times if t <= t_k + 1e-9)
    start = t_k
    for t in reversed(ts[:-1] if ts and abs(ts[-1] - t_k) < 1e-9 else ts):
        if start - t <= gap:
            start = t
        else:
            break
    return start


def match_new(plans, t_k, new_m):
    """사건의 새 길: t_k 앞 2 s ~ 뒤 0.2 s 안, 길이가 로그 new 값과 맞는 가장 늦은 /plan."""
    c = [
        p
        for p in plans
        if t_k - 2.0 <= p[0] <= t_k + 0.2 and abs(length(p[1]) - new_m) <= LEN_TOL_M
    ]
    return max(c, key=lambda p: p[0]) if c else None


def match_kept(kepts, t_k, kept_m):
    """돌려준 길: t_k 앞 0.2 s ~ 뒤 2 s 안, 길이가 로그 kept 값과 맞는 가장 이른 /plan_kept."""
    c = [
        p
        for p in kepts
        if t_k - 0.2 <= p[0] <= t_k + 2.0 and abs(length(p[1]) - kept_m) <= LEN_TOL_M
    ]
    return min(c, key=lambda p: p[0]) if c else None


def find_origin(plans, before_t, pts):
    """before_t 앞 /plan 가운데 pts를 끝부분으로 그대로 가진 가장 최근 것."""
    for p in sorted((p for p in plans if p[0] < before_t), key=lambda p: -p[0]):
        if is_suffix(p[1], pts):
            return p
    return None


def rebuild_origin(plans, before_t, kept_times):
    """KEEP로 답하지 않은 가장 최근 /plan(before_t 앞)."""
    for p in sorted((p for p in plans if p[0] < before_t), key=lambda p: -p[0]):
        if not any(p[0] <= t <= p[0] + KEEP_ANSWER_S for t in kept_times):
            return p
    return None


# ---- bag ----
def read_bag(bag: Path, topics: list) -> dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = (bag / "metadata.yaml").read_text(encoding="utf-8", errors="replace")
    sid = "mcap" if "storage_identifier: mcap" in meta else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=sid),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    out = {t: [] for t in want}
    if not want:
        return out
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    while reader.has_next():
        topic, data, t = reader.read_next()
        m = deserialize_message(data, cls[topic])
        if types[topic] == "nav_msgs/msg/Path":
            out[topic].append((t * 1e-9, [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
        else:
            pose = m.pose.pose if hasattr(m.pose, "pose") else m.pose
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            out[topic].append((t * 1e-9, pose.position.x, pose.position.y, yaw))
    return out


def bag_topics(bag: Path) -> set:
    meta = bag / "metadata.yaml"
    if not meta.is_file():
        return set()
    return set(re.findall(r"name: (/\S+)", meta.read_text(encoding="utf-8", errors="replace")))


# ---- 몸 틈 ----
def perimeter(footprint, step=BODY_STEP_M):
    out = []
    poly = list(footprint)
    for a, b in zip(poly, poly[1:] + poly[:1], strict=True):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out


def body_gap(local, a, b) -> float:
    """두 몸(같은 발자국, 자세 a · b = (x, y, yaw))의 둘레 점 사이 최소 거리."""
    import numpy as np

    def world(p):
        c, s = math.cos(p[2]), math.sin(p[2])
        return np.stack(
            [p[0] + c * local[:, 0] - s * local[:, 1], p[1] + s * local[:, 0] + c * local[:, 1]],
            axis=1,
        )

    pa, pb = world(a), world(b)
    d = np.hypot(pa[:, None, 0] - pb[None, :, 0], pa[:, None, 1] - pb[None, :, 1])
    return float(d.min())


def at(track, t):
    """track [(t, x, y, yaw)]에서 t 이하 마지막 표본."""
    import bisect

    ts = [r[0] for r in track]
    i = bisect.bisect_right(ts, t) - 1
    return track[i] if i >= 0 else None


# ---- 판 하나 ----
def scan_run(run: Path, geom=None, judge=None) -> list:
    """run: 판 폴더(launch.log를 읽음) 또는 launch 로그 파일(그 폴더를 판 폴더로 봄)."""
    log = run if run.is_file() else run / "launch.log"
    run = log.parent
    lines = parse_log(log)
    keeps = keep_lines(lines)
    ends = goal_ends(lines)
    raw_events = read_events_csv(run / "events.csv")
    events = align_events(raw_events, lines)
    poses = read_robots_csv(run / "robots.csv")
    to_csv = wall_to_csv(raw_events, lines) if poses else None
    cleaners = set()
    rec = run / "fleet_record.jsonl"
    if rec.is_file():
        with rec.open(encoding="utf-8", errors="replace") as f:
            head = json.loads(f.readline() or "{}")
        cleaners = set(head.get("cleaners") or [])
    if not any(k == "kept" for v in keeps.values() for _t, k, _a, _b in v):
        return []
    bag = run / "bag"
    have = bag_topics(bag)
    robots = sorted({r for r, v in keeps.items() if any(k == "kept" for _t, k, _a, _b in v)})
    topics = []
    for r in sorted({r for r in keeps} | {f"pode{i}" for i in (1, 2, 3)}):
        for name in ("plan", "plan_kept", "sim/truth"):
            if f"/{r}/{name}" in have and (name == "sim/truth" or r in robots):
                topics.append(f"/{r}/{name}")
    data = read_bag(bag, topics) if topics else {}
    t0 = lines[0][0] if lines else 0.0
    local = None
    if geom is not None:
        import numpy as np

        local = np.array(perimeter(geom["footprint"]), dtype=float)
    rows = []
    for r in robots:
        kept_times = [t for t, k, _a, _b in keeps[r] if k == "kept"]
        plans = data.get(f"/{r}/plan", [])
        kepts = data.get(f"/{r}/plan_kept", [])
        truth = data.get(f"/{r}/sim/truth", [])
        for t_k, kind, new_m, kept_m in keeps[r]:
            if kind != "kept":
                continue
            row = {
                "run": str(log),
                "robot": r,
                "role": "cleaner" if r in cleaners else "carrier",
                "t_rel_s": round(t_k - t0, 1),
                "new_m": new_m,
                "kept_m": kept_m,
            }
            c0 = chain_start(kept_times, t_k)
            row["chain_s"] = round(t_k - c0, 1)
            new = match_new(plans, t_k, new_m) if plans else None
            age = first = None
            method = "log"
            len_ok = ""
            first_pt = None
            if plans and kepts:
                ret = match_kept(kepts, t_k, kept_m)
                if new is not None and ret is not None:
                    org = find_origin(plans, new[0] - 0.01, ret[1])
                    if org is not None:
                        method = "exact"
                        age = t_k - org[0]
                        first_pt = ret[1][0]
                        first = math.dist(new[1][0], first_pt)
                        len_ok = "yes"
            if method == "log" and plans and new is not None:
                org = rebuild_origin(plans, new[0] - 0.01, kept_times)
                if org is not None and org[1]:
                    rest = org[1][nearest(org[1], new[1][0]) :]
                    method = "rebuild"
                    age = t_k - org[0]
                    first_pt = rest[0]
                    first = math.dist(new[1][0], first_pt)
                    len_ok = (
                        "yes" if abs(length(rest) - kept_m) <= 0.02 else f"no({length(rest):.2f})"
                    )
            # 로그만으로 본 나이(모든 사건에 적어 bag 방법과 비교한다)
            mine = [(t, c, d) for t, s, c, d in events if s == r]
            log_kind, gap, same, other, upper = log_age(
                t_k, c0, boundaries(r, lines, events, r in cleaners), nav_ends(r, lines)
            )
            row["log_kind"] = log_kind
            row["leg_gap_s"] = None if gap is None else round(gap, 1)
            row["same_target_prev_s"] = None if same is None else round(same, 1)
            row["other_nav_between"] = "yes" if other else ""
            row["age_upper_s"] = None if upper is None else round(upper, 1)
            changed = [t for t, k, _n, _o in keeps[r] if k == "changed"]
            cb = changed_bound(t_k, c0, changed)
            row["age_changed_s"] = None if cb is None else round(cb, 1)
            cb = changed_bound(t_k, c0, changed, gap=math.inf)
            row["age_last_changed_s"] = None if cb is None else round(cb, 1)
            row["method"] = method
            row["age_s"] = None if age is None else round(age, 1)
            row["first_m"] = None if first is None else round(first, 3)
            row["len_ok"] = len_ok
            tr = at(truth, t_k) if truth else None
            row["first_truth_m"] = (
                round(math.dist((tr[1], tr[2]), first_pt), 3)
                if tr is not None and first_pt is not None
                else None
            )
            # 사건 뒤: 그 goal이 끝날 때까지(상한 30 s)
            later = [(t, s) for t, s in ends.get(r, []) if t > t_k]
            t_end, status = (
                later[0]
                if later and later[0][0] - t_k <= WINDOW_CAP_S
                else (t_k + WINDOW_CAP_S, "open")
            )
            row["window_s"] = round(t_end - t_k, 1)
            row["end"] = status
            nxt = [d for t, c, d in mine if c == "SEGMENT_DONE" and t >= t_k]
            row["next_segment"] = nxt[0] if nxt else ""
            blocks = [
                f"{c}:{d}"[:60]
                for t, c, d in mine
                if t_k <= t <= t_end
                and (c in BLOCK_CODES or (c == "LOCAL_YIELD" and "BLOCKED" in d))
            ]
            blocks += [
                f"END:{s}" for t, s in ends.get(r, []) if t_k <= t <= t_end and s in BAD_ENDS
            ]
            row["blocked"] = "; ".join(blocks)
            row["shelf_min_m"] = row["wall_min_m"] = row["robot_min_m"] = None
            if truth and judge is not None and geom is not None:
                win = [(t, x, y, w) for t, x, y, w in truth if t_k <= t <= t_end]
                if win:
                    c = judge.contact(win, geom)
                    row["shelf_min_m"] = (
                        None if c["min_gap_shelf_m"] is None else round(c["min_gap_shelf_m"], 4)
                    )
                    row["wall_min_m"] = round(c["min_gap_outer_wall_m"], 4)
                    best = math.inf
                    for o in {f"pode{i}" for i in (1, 2, 3)} - {r}:
                        other = data.get(f"/{o}/sim/truth", [])
                        if not other:
                            continue
                        for t, x, y, w in win[::3]:
                            p = at(other, t)
                            if p is None or math.dist((x, y), (p[1], p[2])) > 0.25:
                                continue
                            best = min(best, body_gap(local, (x, y, w), (p[1], p[2], p[3])))
                    row["robot_min_m"] = None if best == math.inf else round(best, 4)
            row["shelf_circle_min_m"] = row["wall_circle_min_m"] = None
            s0 = to_csv(t_k) if to_csv is not None else None
            s1 = to_csv(t_end) if to_csv is not None else None
            if not truth and poses.get(r) and s0 is not None and s1 is not None and geom:
                # 참 자세 bag이 없으면 robots.csv(0.5 s, 시뮬레이션 시각, 방향 없음)를
                # 외접원으로 본다
                win = densify([(x, y) for ts, x, y in poses[r] if s0 <= ts <= s1])
                if win:
                    sg, wg = circle_gaps(win, geom)
                    row["shelf_circle_min_m"] = None if sg is None else round(sg, 4)
                    row["wall_circle_min_m"] = None if wg is None else round(wg, 4)
            rows.append(row)
    return rows


COLUMNS = [
    "run",
    "robot",
    "role",
    "t_rel_s",
    "new_m",
    "kept_m",
    "method",
    "age_s",
    "first_m",
    "first_truth_m",
    "len_ok",
    "chain_s",
    "log_kind",
    "leg_gap_s",
    "same_target_prev_s",
    "other_nav_between",
    "age_upper_s",
    "age_changed_s",
    "age_last_changed_s",
    "window_s",
    "end",
    "next_segment",
    "blocked",
    "shelf_min_m",
    "wall_min_m",
    "robot_min_m",
    "shelf_circle_min_m",
    "wall_circle_min_m",
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument(
        "--judge-dir",
        default="",
        help="cleaner_judge.py가 있는 폴더(진열대 · 벽 틈). 비면 틈을 재지 않는다",
    )
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args(argv)
    judge = geom = None
    if a.judge_dir:
        sys.path.insert(0, a.judge_dir)
        import cleaner_judge as judge

        geom = judge.default_geom()
    rows = []
    for run in a.runs:
        try:
            got = scan_run(Path(run), geom, judge)
        except Exception as e:  # 한 판이 깨져도 나머지는 센다
            print(f"{run}: {type(e).__name__}: {e}", file=sys.stderr)
            got = [{"run": run, "method": f"error:{type(e).__name__}"}]
        rows += got
        print(f"{run}: {len(got)}", file=sys.stderr)
    with open(a.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        for row in rows:
            w.writerow({k: row.get(k) for k in COLUMNS})
    errors = sum(1 for row in rows if str(row.get("method", "")).startswith("error:"))
    print(json.dumps({"events": len(rows), "errors": errors}))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
