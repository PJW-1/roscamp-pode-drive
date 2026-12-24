# ---- 정해 둔 움직임을 하나씩 검사해 되는 것을 고르는 규칙(agent_by_rule, 기본 끔). 모델에 묻지 않는다 ----
# 에이전트와 같은 자리에서, 같은 상태(Frame)와 같은 관제 검사(drive.check)로 고르고, 고른 뒤의 길(보내기 직전 재검사 · 단계마다
# 새 지도로 재검사 · 위치 확인 · 돌 자리 확인 · 넘기기)도 같다. 다른 것은 고르는 쪽뿐이다.
# 고르기: MOVES를 차례로 검사해, 관제 검사를 통과하고 끝난 자리에서 한 바퀴 돌 수 있는 첫 움직임. 그런 것이 없으면 통과한 것
# 가운데 끝난 자리의 도는 여유가 가장 크고 지금보다 나아지는 것. 이 막힘에서 이미 해 본 움직임은 뺀다.
# 그것도 없으면 아무것도 고르지 않고 룰 복구로 넘긴다.
from __future__ import annotations

from . import drive
from .contract import FROM_RULE, NO_ACTION, Decision
from .view import TURN_ROOM_M, inside_held, turn_room

BETTER_M = 0.005  # 돌 자리가 안 나는 움직임은 도는 여유가 이만큼은 늘어야 고른다


def _both(text: str) -> tuple:
    """{a}와 {b}를 왼쪽 · 오른쪽으로, 그리고 뒤집어서."""
    return text.format(a="left", b="right"), text.format(a="right", b="left")


# 덜 움직이는 것부터: 곧은 후진, 휘는 후진, 옆으로 비켜 물러나기, 곧은 전진, 휘는 전진, 돌아서 가기, 물러나 돌아서 가기,
# 앞뒤로 나누어 방향 바꾸기. 크기는 로봇이 할 수 있는 범위(drive.py)를 고르게 나눈 것이고 자리에 맞춘 값이 아니다
MOVES = (
    *(f"back {m:.2f}" for m in (0.04, 0.06, 0.08, 0.10, 0.15)),
    *(t for m, deg in ((0.06, 20), (0.08, 30), (0.12, 45), (0.15, 55)) for t in _both(f"back {m:.2f} {{a}} {deg}")),
    *(t for m, deg in ((0.06, 20), (0.08, 30), (0.12, 45))
      for t in _both(f"back {m:.2f} {{a}} {deg}; back {m:.2f} {{b}} {deg}")),
    *(f"forward {m:.2f}" for m in (0.10, 0.15, 0.25)),
    *(t for m, deg in ((0.10, 35), (0.15, 55), (0.25, 45), (0.25, 90)) for t in _both(f"forward {m:.2f} {{a}} {deg}")),
    *(t for deg in (30, 60, 90, 120, 150, 180) for m in (0.10, 0.25) for t in _both(f"turn {{a}} {deg}; forward {m:.2f}")),
    *(t for back in (0.04, 0.08) for deg in (45, 90, 135) for t in _both(f"back {back:.2f}; turn {{a}} {deg}; forward 0.25")),
    *(t for m, deg in ((0.06, 20), (0.10, 35)) for t in _both(f"back {m:.2f} {{a}} {deg}; forward 0.10 {{a}} 35")),
    *(t for m, deg in ((0.06, 20), (0.10, 35)) for t in _both(f"forward 0.10 {{a}} 35; back {m:.2f} {{a}} {deg}")),
    *_both("back 0.06 {a} 20; forward 0.10 {a} 35; back 0.06 {a} 20; forward 0.10 {a} 35"),
)


def pick(frame, tried=()) -> str:
    """고른 움직임(없으면 빈 글). tried는 이 막힘에서 이미 해 본 단계 글들."""
    if frame.near is None:
        return ""
    best, most = "", (turn_room(frame.site, frame.near) or 0.0) + BETTER_M
    for text in MOVES:
        legs = drive.parse(text)
        if drive.write(legs) in tried or drive.check(frame, legs, inside_held):
            continue
        end = frame.pose
        for leg in legs:
            end = drive.place(end, drive.road(leg)[-1])
        room = turn_room(frame.site, drive.standing(frame, end).near)
        if room is None:
            continue
        if room >= TURN_ROOM_M:
            return text
        if room > most:
            best, most = text, room
    return best


def decide(robot: str, gate, tried=()) -> Decision:
    """gate(FrozenGateway)에 고른 움직임을 낸다. 관제 검사는 그 안에서 한 번 더 한다."""
    text = pick(gate.frame, tried)
    if not text:
        return Decision(FROM_RULE, handoff=NO_ACTION, note="no listed move passes the check and gives more room")
    result = gate.drive(robot, text)
    return Decision(FROM_RULE, gate.chosen, result, handoff="" if result.ok else NO_ACTION, note=result.detail)
