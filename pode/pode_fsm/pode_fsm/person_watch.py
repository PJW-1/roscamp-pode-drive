# ---- 사람 모형 · 카트 비전 판단의 설정값과 순수 계산 ----
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from pode_fsm.geometry import Point, Polyline

PERSON = "person"
CART = "cart"

Rect = tuple[float, float, float, float]
Zone = tuple[str, tuple[Rect, ...]]

# 우회 거절 사유(로그에 남긴다)
NO_PATH = "no_path"
LEAVES_ZONE = "leaves_zone"
TOO_LONG = "too_long"
NOT_JOINED = "not_joined"
TOO_CLOSE = "too_close"
COSTMAP = "costmap"


# ---- 사람 모형 판단 설정(기본 꺼짐) ----
@dataclass(frozen=True)
class PersonParams:
    enabled: bool = False
    wait_s: float = 3.0  # 사람 모형 앞에서 기다리는 초(제안값, 사용자가 정함)
    cart_settle_s: float = 1.2  # 카트: 전역 코스트맵(1 Hz)에 실릴 때까지만 선다
    stop_m: float = 0.65  # 길을 따라 이 안이면 선다: MPPI 지평 약 0.50 + 팽창 0.15
    corridor_m: float = 0.12  # 길에서 옆으로 이 거리 안이면 길 위로 본다
    plan_bend_m: float = 0.15  # Nav2 길에는 폭을 이만큼 더 넓힌다: 전역 코스트맵 팽창 반지름
    clear_s: float = 0.5  # 이만큼 길 위에 안 보이면 비켰다고 본다
    # 서 있는 동안 사람이 길에서 멀어지는 것을 보았으면(옆 거리가 leave_mps보다 빨리 늚)
    # 기다림이 끝난 뒤 우회 물음을 이만큼까지 미룬다. 2.0 s: p_leave 장면(0.15 m/s)에서 길 가운데부터
    # corridor_m 0.12 밖까지 0.8 s + clear_s 0.5 s + 감지 늦음 약 0.2 s = 1.5 s에 여유를 둔 값
    # (사용자 12-11 결정 1, 판 전에 정함)
    leave_defer_s: float = 2.0
    leave_mps: float = 0.05  # 이보다 빨리 길에서 멀어져야 멀어지는 중으로 본다(감지 흔들림 2.5 cm/0.5 s를 넘는 값)
    stale_s: float = 0.5  # 비전 메시지가 이만큼 없으면 끊김
    score_min: float = 0.5
    person_classes: tuple[str, ...] = (PERSON,)
    cart_classes: tuple[str, ...] = (CART,)
    lost_classes: tuple[str, ...] = ("camera_lost", "scan_lost")
    rejoin_m: float = 0.30  # 물체 너머 이만큼에서 원래 길로 돌아온다
    # 우회 길을 따를 controller: 충돌 검사가 늘 켜진 넓은 구역 goal controller
    detour_controller: str = "FollowPathGoal"
    detour_max_m: float = 1.5
    detour_tries: int = 2
    retry_s: float = 1.0
    plan_timeout_s: float = 2.0
    plan_fresh_s: float = 2.0  # nav_goal 다리: 이보다 오래된 Nav2 길은 쓰지 않는다
    zones: tuple[Zone, ...] = ()  # 비면 우회하지 않는다
    no_detour_prefixes: tuple[str, ...] = ("clean_line_",)
    # 서 있는 동안 "다시 가도 되나"를 Nav2 길 대신 선 때 자리 → 선 때 다리 목표 곧은 줄에서 본다
    # (nav_goal 다리만, 비전 · 라이다 모두. 서는 판단은 그대로 Nav2 길, 사용자 12-11 22:00 결정)
    resume_straight: bool = False
    # 거짓이면 사람을 본 뒤 비전이 끊긴 동안 라이다로 다시 가지 않고 사람처럼 기다려 우회를 묻는다
    cut_lidar_resume: bool = True


# ---- 비전 감지 한 개(map 틀) ----
@dataclass(frozen=True)
class Seen:
    kind: str
    x: float
    y: float


def kind_of(class_id: str, p: PersonParams) -> str | None:
    if class_id in p.person_classes:
        return PERSON
    if class_id in p.cart_classes:
        return CART
    return None


# ---- 구역 글 읽기: "HALL:x0,y0,x1,y1,x0,y0,x1,y1;EXPRESS:..." ----
def parse_zones(text: str) -> tuple[Zone, ...]:
    zones = []
    for part in text.split(";"):
        part = part.strip()
        if not part:
            continue
        name, _, nums = part.partition(":")
        values = [float(v) for v in nums.replace(" ", "").split(",") if v]
        if not name.strip() or not values or len(values) % 4:
            raise ValueError(f"zone needs a name and x0,y0,x1,y1 groups: {part!r}")
        rects = tuple((min(a, c), min(b, d), max(a, c), max(b, d))
                      for a, b, c, d in zip(*[iter(values)] * 4, strict=True))
        zones.append((name.strip(), rects))
    return tuple(zones)


def _inside(rect: Rect, p: Sequence[float]) -> bool:
    x0, y0, x1, y1 = rect
    return x0 <= p[0] <= x1 and y0 <= p[1] <= y1


# 선분 a→b 가운데 사각형 안인 구간 [t0, t1] (Liang-Barsky), 없으면 None
def _clip(a: Point, b: Point, rect: Rect) -> tuple[float, float] | None:
    t0, t1 = 0.0, 1.0
    for p0, d, lo, hi in ((a[0], b[0] - a[0], rect[0], rect[2]),
                          (a[1], b[1] - a[1], rect[1], rect[3])):
        if d == 0.0:
            if p0 < lo or p0 > hi:
                return None
            continue
        u0, u1 = sorted(((lo - p0) / d, (hi - p0) / d))
        t0, t1 = max(t0, u0), min(t1, u1)
    return (t0, t1) if t0 <= t1 else None


# 선분 전체가 사각형들의 합집합 안인가(틈 없이 이어져야 함)
def _covered(a: Point, b: Point, rects: Sequence[Rect]) -> bool:
    spans = sorted(s for r in rects if (s := _clip(a, b, r)) is not None)
    reach = 0.0
    for t0, t1 in spans:
        if t0 > reach + 1e-9:
            return False
        reach = max(reach, t1)
    return reach >= 1.0 - 1e-9


# 원래 길이 지나는 구역만 허용한다(그 구역은 관제가 이 다리에 내준 곳)
def zones_on(zones: Sequence[Zone], points: Sequence[Point]) -> list[Rect]:
    rects: list[Rect] = []
    for _, zr in zones:
        if any(_inside(r, p) for r in zr for p in points):
            rects.extend(zr)
    return rects


# ---- 길 위 여부: 로봇에서 길을 따라 잰 거리, 길 밖이면 None ----
def along_on(line: Polyline, here_s: float, point: Point, corridor_m: float,
             reach_m: float) -> float | None:
    s, off = line.project(point, s_min=here_s)
    along = s - here_s
    if off > corridor_m or along > reach_m:
        return None
    return along


# ---- 우회 길 검사: 빈 문자열이면 통과 ----
def detour_problem(points: Sequence[Point], start: Point, goal: Point, rects: Sequence[Rect],
                   seen: Sequence[Point], p: PersonParams, join_m: float) -> str:
    if len(points) < 2:
        return NO_PATH
    if math.dist(points[0], start) > join_m or math.dist(points[-1], goal) > join_m:
        return NOT_JOINED
    line = Polyline(points)
    if not all(_covered(a, b, rects) for a, b in zip(points, points[1:])):
        return LEAVES_ZONE
    if line.length > p.detour_max_m:
        return TOO_LONG
    # 전역 코스트맵에 물체가 아직 없으면 길이 물체를 지난다: 보이는 물체 모두를 본다
    if any(line.project(q)[1] <= p.corridor_m for q in seen):
        return TOO_CLOSE
    return ""
