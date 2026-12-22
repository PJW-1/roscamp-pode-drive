"""고장 판의 판단(ROS · Gazebo 없음). inject.py가 판 중에, fault_judge.py가 판 뒤에 같은 함수를 쓴다.
정의는 README.md 2절(판 전 기준)과 같다. 값을 바꾸면 README도 같은 커밋에서 바꾼다(판을 돌린 뒤에는 바꾸지 않는다).
자세 track은 (t, x, y, yaw) 목록이고 t는 시뮬 시각(s), 시각 차례로 쌓인다."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "tools/nav_bench"), str(ROOT / "pc/fleet_core")]
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402

# ---- 막힘 · 풀림 (README 2.3) ----
STOP_S = 1.0  # 이만큼 서 있으면 막힘 시작
STOP_M = 0.01  # 그동안 자리가 이만큼 안에 머묾
STOP_RAD = 0.05  # 그동안 방향이 이만큼 안에 머묾
SOLVE_M = 0.25  # 막힌 자리에서 이만큼 벗어나고
TOWARD_M = 0.10  # 지금 목표까지 거리가 막힌 자리에서 잰 것보다 이만큼 줄면 풀림
GOAL_M = 0.10  # 또는 목표에 이만큼 닿으면 풀림
LIMIT_S = 120.0  # 막힘 시작부터 이 안에 못 풀면 실패
NO_EFFECT_S = {"F4": 45.0, "PS": 45.0, "PP": 30.0, "F7": 60.0}  # 넣은 뒤 이 안에 막힘이 없으면 효과 없음(나머지 60 s)
NO_EFFECT_DEFAULT_S = 60.0
ARM_S = 150.0  # 넣을 기회를 기다리는 상한. 넘으면 "못 넣음"
SETTLE_S = 5.0  # 한 고장을 치운 뒤 다음 고장을 기다리기 시작하기까지
CLEAR_AFTER_SOLVED_S = 3.0  # 풀린 뒤 물건을 치우기까지
WAIT_NODE_M = 0.12  # 대기 · 도크 · 주차 지점 이만큼 안에서 선 것은 막힘으로 치지 않는다

# ---- 경기장 ----
FLEET_MAP = ROOT / "pc/fleet_core/fleet_core/data/fleet_map_v7.yaml"
AISLES = {"middle": (0.404, 0.754), "south": (0.0, 0.364)}  # y 띠
AISLE_X = (0.704, 1.574)  # 진열대 옆 구간
GAP_X = (1.014, 1.264)  # 남쪽 진열대 틈(가운데 · 아래 통로가 이어지는 곳)
GAP_CX = 1.139
YARD = (0.12, 0.30, 0.66, 0.66)  # 넓은 곳(F6 · F2): 주차 칸 입구와 출고 쪽 사이
BOX = (0.14, 0.09, 0.25)  # 상자 크기(판 상자와 같음): 길이(앞뒤) · 폭 · 높이
PERSON_R, PERSON_H = 0.04, 0.25  # 사람 모형(tools/nav_bench/scenarios.yaml person과 같음)
PERSON_V = 0.6  # 사람 걸음(m/s)
STAND_S = 40.0  # 서 있는 사람이 서 있는 시간
WALL_T = 0.04  # 통로 막는 판 두께
WALL_X = (0.99, 1.42)  # 통로 막는 판 자리(틈 바깥, 판 상자와 겹치지 않는 곳)


def _site():
    """지도의 지점과 고정 경로. 도크(W · O) · 앞 자리(W_F · O_F) · 주차 칸은 지도의 마커 표가 만든 것을 그대로 쓴다."""
    site = load_fleet_map(FLEET_MAP)
    front = {f.node for f in site.fronts.values() if f.made}  # 도킹 전용 앞 자리(칸 입구 E-n은 아니다)
    nodes = {n: (v.x, v.y, "dock" if n in front else v.kind) for n, v in site.nodes.items()}
    # 지도의 고정 경로(급행 · 도크 · 주차 칸 길). 이 길을 달리는 controller는 충돌 검사를 끈다(실물 · 시뮬 같음)
    paths = yaml.safe_load(FLEET_MAP.read_text(encoding="utf-8"))["paths"]
    return nodes, {n: [nodes[p][:2] if isinstance(p, str) else tuple(p) for p in v["points"]] for n, v in paths.items()}


NODES, PATHS = _site()
FIXED_PATHS = list(PATHS.values())
FIXED_M = 0.08  # 넣는 물건은 고정 경로 선에서 이만큼 넘게 떨어진다(몸 반폭 0.056 + 여유): 고정 경로 로봇은 물건을 돌아가지 않는다
WAIT_NODES = {n: (x, y) for n, (x, y, k) in NODES.items() if k in ("wait", "dock", "parking")}
BODY = mt.footprint()
STATICS = mt.arena_rects()
KEEPOUTS = [(1.72, 0.335, 2.04, 0.69), (0.45, 0.0, 0.57, 0.2), (0.19, 0.0, 0.31, 0.2)]  # 지도 금지 구역 가운데 넣는 데 쓰는 것


def rect_at(cx, cy, length, width, yaw):
    """가운데 (cx, cy), 방향 yaw로 앞뒤 length · 옆 width인 사각형(꼭짓점 넷)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2), (length / 2, -width / 2)]
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts]


def body_at(x, y, yaw):
    return mv.to_world(BODY, x, y, yaw)


def gap(poly_a, poly_b):
    return mv.poly_dist(poly_a, poly_b)


def circle_poly(x, y, r=PERSON_R, n=12):
    return [(x + r * math.cos(k * math.tau / n), y + r * math.sin(k * math.tau / n)) for k in range(n)]


def aisle_of(x, y):
    if not AISLE_X[0] <= x <= AISLE_X[1]:
        return None
    return next((n for n, (a, b) in AISLES.items() if a <= y <= b), None)


NEAR_M = {"F1": 0.3, "F6": 0.3, "F2": 0.45, "F3": 0.45, "F4": 0.7, "F5": 1.2, "PP": 1.0, "PS": 0.9, "F7": 0.9}


def near_of(kind, detail):
    """막힘으로 셀 곳: 넣은 것(옮긴 자리 · 상자 · 판 · 사람 · 판 상자) 둘레 (x, y, 반지름). 그 밖에서 선 것은 이 고장의 막힘이 아니다."""
    d = detail or {}
    xy = {"F1": d.get("to"), "F6": d.get("to"), "F2": d.get("box"), "F3": d.get("box"), "F4": d.get("box"),
          "F5": d.get("wall"), "PS": d.get("person"), "PP": [GAP_CX, (d.get("robot") or [0, 0])[1]] if d.get("robot") else None}.get(kind)
    return (xy[0], xy[1], NEAR_M[kind]) if xy else None


def band_of(y):
    """y가 든 통로 띠 이름(x는 보지 않는다: 통로로 들어가는 길목 포함)."""
    return next((n for n, (a, b) in AISLES.items() if a <= y <= b), None)


def path_crosses(points, x, band, tol=0.05):
    """길이 띠 band 안에서 x를 tol 안으로 지나는지."""
    y0, y1 = AISLES[band]
    return any(abs(px - x) <= tol and y0 <= py <= y1 for px, py in points)


def ahead(x, y, yaw, fwd, side=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * fwd - s * side, y + s * fwd + c * side


# ---- 막힘 · 풀림 판단 ----
def near_wait_node(x, y):
    return next((n for n, (nx, ny) in WAIT_NODES.items() if math.hypot(x - nx, y - ny) <= WAIT_NODE_M), None)


def still_since(track, t):
    """t에 끝나는 STOP_S 동안 섰으면 그 시작 시각, 아니면 None. 표본이 STOP_S를 덮어야 한다(끝에서 거꾸로 본다)."""
    end, span = None, []
    for p in reversed(track):
        if p[0] > t:
            continue
        if end is None:
            end = p
        if p[0] < t - STOP_S:
            break
        span.append(p)
    if end is None or not span or end[0] < t - 0.2 or span[-1][0] > t - STOP_S + 0.15:
        return None
    for p in span:
        if math.hypot(p[1] - end[1], p[2] - end[2]) > STOP_M or abs(math.remainder(p[3] - end[3], math.tau)) > STOP_RAD:
            return None
    return span[-1][0]


def _counts(p, near):
    return near_wait_node(p[1], p[2]) is None and (near is None or math.hypot(p[1] - near[0], p[2] - near[1]) <= near[2])


def stuck_now(track, t0, near=None):
    """판 중: 마지막 표본에서 STOP_S 섰고 그 시작이 t0 뒤면 (시작 시각, 자리). 대기 · 도크 · 주차 지점 곁은 뺀다.
    near=(x, y, r)이면 그 점 r 안에서 선 것만 센다(F7 뒤 로봇)."""
    if not track:
        return None
    start = still_since(track, track[-1][0])
    if start is None or start < t0 - 1e-6:
        return None
    p = next(q for q in track if q[0] >= start)
    return (start, (p[1], p[2])) if _counts(p, near) else None


def first_stuck(track, t0, t1, step=0.1, near=None):
    """판 뒤: t0 뒤 t1까지 처음 STOP_S 선 때의 (시작 시각, 자리). 판 중 stuck_now를 0.1 s마다 부른 것과 같다."""
    part = [p for p in track if t0 - STOP_S - 0.5 <= p[0] <= t1]
    t = t0 + STOP_S
    while t <= t1:
        start = still_since(part, t)
        if start is not None and start >= t0 - 1e-6:
            p = next(q for q in part if q[0] >= start)
            if _counts(p, near):
                return start, (p[1], p[2])
        t += step
    return None


def goal_at(goals, t):
    """goals: (t, gx, gy) 차례 목록. t 때의 지금 목표."""
    g = None
    for gt, gx, gy in goals:
        if gt > t:
            break
        g = (gx, gy)
    return g


def solved_at(track, goals, t_stuck, at, t1, legs=()):
    """막힘 시작 t_stuck, 막힌 자리 at에서 t1까지 처음 풀린 시각(없으면 None).
    풀림: 막힌 자리에서 SOLVE_M 넘게 벗어나고 그때 목표까지 거리가 (막힌 자리에서 그 목표까지) - TOWARD_M 이하,
    또는 막힌 자리에서 GOAL_M 밖이던 그때 목표에 GOAL_M 안으로 닿음.
    legs(그 로봇의 SEGMENT_DONE (시각, 끝 점 이름)들)를 주면, 막힌 뒤 관제가 그때 목표인 점을 지났다고 적었고 막힌 자리에서
    TOWARD_M 넘게 벗어난 때도 풀림이다: 고정 경로 다리에는 새 목표 기록이 없어, 지나간 옛 목표까지의 거리만 보면 달리는 로봇을
    막혔다고 센다(고르는 판 t1의 P3). 후진 · 비키기처럼 목표가 아닌 점에서 끝난 다리는 세지 않는다."""
    def at_goal(s, node):
        g = goal_at(goals, s)
        return g is not None and node in NODES and math.dist(NODES[node][:2], g) <= 0.05
    passed = min((s for s, node in legs if s > t_stuck and at_goal(s, node)), default=None)
    for t, x, y, _ in track:
        if t < t_stuck or t > t1:
            continue
        if passed is not None and t >= passed and math.hypot(x - at[0], y - at[1]) >= TOWARD_M:
            return t
        g = goal_at(goals, t)
        if g is None:
            continue
        here, base = math.hypot(x - g[0], y - g[1]), math.hypot(at[0] - g[0], at[1] - g[1])
        if math.hypot(x - at[0], y - at[1]) >= SOLVE_M and here <= base - TOWARD_M:
            return t
        if base > GOAL_M and here <= GOAL_M:
            return t
    return None


def no_effect_s(kind):
    return NO_EFFECT_S.get(kind, NO_EFFECT_DEFAULT_S)


# ---- 넣을 물건이 겹치지 않는지 ----
def fixed_gap(poly):
    return min(gap(poly, [a, b]) for line in FIXED_PATHS for a, b in zip(line, line[1:], strict=False))


def clear_of(poly, poses, statics=True, boxes=(), robot_m=0.06, static_m=0.0, box_m=0.02, skip=(), fixed_m=FIXED_M):
    """poly가 로봇 몸(poses: 로봇 -> (x, y, yaw)) · 진열대 · 벽 · 판 상자 · 고정 경로 선과 정한 거리 넘게 떨어졌으면 참."""
    if fixed_m is not None and fixed_gap(poly) <= fixed_m:
        return False
    for r, (x, y, yaw) in poses.items():
        if r not in skip and gap(poly, body_at(x, y, yaw)) <= robot_m:
            return False
    if statics and any(gap(poly, s) <= static_m for s in STATICS):
        return False
    return not any(gap(poly, b) <= box_m for b in boxes)


def layout_boxes(obstacles_yaml):
    data = yaml.safe_load(Path(obstacles_yaml).read_text(encoding="utf-8"))
    lx, ly = data["size_m"][:2]
    return {n: mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2) for n, (x, y) in data["boxes"].items()}


def path_ahead(points, x, y, dist):
    """길 points에서 (x, y)에 가장 가까운 점부터 길을 따라 dist 간 점과 그 방향. 모자라면 None."""
    if len(points) < 2:
        return None
    k = min(range(len(points)), key=lambda i: math.hypot(points[i][0] - x, points[i][1] - y))
    left = dist
    for a, b in zip(points[k:], points[k + 1:], strict=False):
        seg = math.dist(a, b)
        if seg >= left and seg > 0:
            u = left / seg
            return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])), math.atan2(b[1] - a[1], b[0] - a[0])
        left -= seg
    return None


def path_passes(points, x, y, r):
    return any(math.hypot(px - x, py - y) <= r for px, py in points)


def keepout_inside(x, y):
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in KEEPOUTS)
