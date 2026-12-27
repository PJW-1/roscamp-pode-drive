# ---- 두 로봇을 답 한 번에 함께 움직이기(make_way의 steps · stuck_steps, 스위치 agent_pair) ----
# 다른 로봇의 움직임도 모델이 직접 짠다(사용자 지시 12-26). 검사는 drive와 같은 것(drive.check)을 두 번 한다: 다른 로봇의 단계는 지금 그 로봇의
# 둘레로, 막힌 로봇의 단계는 다른 로봇이 제 단계 끝에 선 것으로 본 둘레로. 둘이 같이 달리는 동안의 사이와 새로 나타난 물체는
# 떠나는 때와 가는 동안 관제가 진짜 지도와 자세로 본다(traffic/zone/agent_pair.py).
# 충돌 검사를 통과한 답은 다 움직인 뒤 막힌 로봇이 돌 자리가 나는지도 본다(room_after). 모자라면 움직이지 않고 되돌려 다시 고르게 하고,
# 끝까지 모자라면 가장 덜 모자란 답을 쓴다(view.FrozenGateway.least_short, 사용자 지시 12-28)
from __future__ import annotations

import math
from dataclasses import replace

from . import drive
from .contract import UNKNOWN_NEAR
from .geometry import Scene

APART_M = 0.185  # 두 로봇의 중심이 이보다 가까워지는 단계는 떠나보내지 않는다(관제의 로봇끼리 검사: 8.5 cm 둘 + 2 cm - 5 mm)
STOP_APART_M = 0.17  # 가는 동안 앞으로 이보다 가까워지면 둘 다 세운다(도는 원 둘의 반지름 합)


def trouble(f, other: str, legs, stuck_legs, inside_held) -> str:
    """f(막힌 로봇의 Frame)에서 other가 legs를, 막힌 로봇이 stuck_legs를 달려도 되나. 안 되면 어느 로봇의 어느 단계가 왜 안 되는지."""
    o = f.asides[other]
    if o.near is None:
        return f"{other}: {UNKNOWN_NEAR}"
    if o.lost:
        return f"{other}: its pose does not fit the map"
    if why := drive.check(o, legs, inside_held):
        return f"{other} {why}"
    if not stuck_legs:
        return ""
    if f.lost:  # 막힌 로봇이 어디 있는지 모르면 두 로봇 사이도 모른다
        return f"{f.robot}: its pose does not fit the map"
    why = drive.check(stands_at(f, other, end(o.pose, legs)), stuck_legs, inside_held)
    return f"{f.robot} {why} (with {other} standing where its own steps end)" if why else ""


def end(pose, legs) -> tuple:
    """legs를 다 달린 자리."""
    for leg in legs:
        pose = drive.place(pose, drive.road(leg)[-1])
    return pose


def stands_at(f, other: str, pose):
    """other가 pose에 선 것으로 본 f. 막힌 로봇의 지도에서 other가 지금 선 자리의 칸은 비우고 pose의 몸은 채운다."""
    o = next(o for o in f.others if o.name == other)
    discs = tuple((*pose[:2], r) if (x, y, r) == (o.x, o.y, o.body_m) else (x, y, r) for x, y, r in f.scene.discs)
    return replace(f, scene=Scene(f.scene.site, f.scene.body_m, discs),
                   others=tuple(replace(q, x=pose[0], y=pose[1], yaw=pose[2], path=()) if q is o else q for q in f.others),
                   near=None if f.near is None else f.near.with_robot_moved((o.x, o.y, o.yaw), pose))


def room_after(f, other: str, legs, stuck_legs, turn_room) -> float | None:
    """둘이 다 달린 뒤 막힌 로봇이 제자리에서 돌 때 남는 거리(음수면 닿는다). 둘레를 모르면 None. turn_room은 view.turn_room이다."""
    around = stands_at(f, other, end(f.asides[other].pose, legs))
    rooms = [turn_room(f.site, drive.standing(around, q).near) for q in drive.stops(f.pose, stuck_legs)]
    return None if None in rooms else min(rooms)


def closest(one, two) -> float:
    """두 로봇의 중심이 앞으로 지날 자리들 사이의 가장 짧은 거리(같은 때가 아니어도 센다)."""
    return min((math.dist(a[:2], b[:2]) for a in one for b in two), default=math.inf)
