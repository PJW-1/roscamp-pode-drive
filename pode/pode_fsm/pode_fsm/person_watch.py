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
ZONE_STEP_M = 0.01


# ---- 사람 모형 판단 설정(기본 꺼짐) ----
@dataclass(frozen=True)
class PersonParams:
    enabled: bool = False
    wait_s: float = 3.0  # 사람 모형 앞에서 기다리는 초(제안값, 사용자가 정함)
    cart_settle_s: float = 1.2  # 카트: 전역 코스트맵(1 Hz)에 실릴 때까지만 선다
    stop_m: float = 0.65  # 길을 따라 이 안이면 선다: MPPI 지평 약 0.50 + 팽창 0.15
    corridor_m: float = 0.12  # 길에서 옆으로 이 거리 안이면 길 위로 본다
    clear_s: float = 0.5  # 이만큼 길 위에 안 보이면 비켰다고 본다
    stale_s: float = 0.5  # 비전 메시지가 이만큼 없으면 끊김
    score_min: float = 0.5
    person_classes: tuple[str, ...] = (PERSON,)
    cart_classes: tuple[str, ...] = (CART,)
    lost_classes: tuple[str, ...] = ("camera_lost", "scan_lost")
    rejoin_m: float = 0.30  # 물체 너머 이만큼에서 원래 길로 돌아온다
    detour_max_m: float = 1.5
    detour_tries: int = 2
    retry_s: float = 1.0
    plan_timeout_s: float = 2.0
    plan_fresh_s: float = 2.0  # nav_goal 다리: 이보다 오래된 Nav2 길은 쓰지 않는다
    zones: tuple[Zone, ...] = ()  # 비면 우회하지 않는다
    no_detour_prefixes: tuple[str, ...] = ("clean_line_",)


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
    # 점 사이 선분도 본다: 촘촘히 뽑아 모두 구역 안이어야 한다
    dense = line.sample(0.0, line.length, ZONE_STEP_M)
    if not all(any(_inside(r, q) for r in rects) for q in dense):
        return LEAVES_ZONE
    if line.length > p.detour_max_m:
        return TOO_LONG
    # 전역 코스트맵에 물체가 아직 없으면 길이 물체를 지난다: 보이는 물체 모두를 본다
    if any(line.project(q)[1] <= p.corridor_m for q in seen):
        return TOO_CLOSE
    return ""
