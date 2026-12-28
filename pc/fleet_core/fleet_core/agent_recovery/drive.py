# ---- 에이전트가 직접 짜는 짧은 움직임(drive 도구): 글로 받은 단계 풀기 · 관제 검사 · 될 만한 보기 만들기 ----
# 로봇은 바퀴 둘이 따로 돌아 곧게 앞뒤로, 휘면서 앞뒤로, 제자리에서 도는 것이 모두 된다. 옆으로만 못 간다.
# 단계는 지금 몸 기준이라 지도 좌표가 필요 없고, 다른 자리 같은 상황에서 그대로 다시 쓸 수 있다(memory.py).
# 로봇 프로그램이 할 수 있는 것만 받는다: 곧은 후진은 Nav2 BackUp, 휘는 후진은 FollowPathReverse, 앞으로는
# FollowPathGuarded(충돌 검사를 켠 것). 이것은 앞보기 점(10 cm 앞)이 0.15 rad 넘게 어긋나면 제자리에서 돌고 떠나므로,
# 도는 단계는 20도부터이고 앞으로 가는 단계가 따른다. 휘는 전진이 먼저 도는 자리와, 덜 돈 채 떠나는 자리까지 검사한다.
from __future__ import annotations

import math
import re
from dataclasses import dataclass, replace

from fleet_core.fleet_map.keepout import in_keepout

from . import facts, known_map
from .contract import BACK_UP_MAX_M, BACK_UP_MIN_M, UNKNOWN_NEAR
from .local_map import NEARER_M, TOUCH_M

FORWARD_MIN_M, FORWARD_MAX_M = 0.10, 0.45
SHORT_M = 0.05  # 로봇은 5 cm 안이면 다 온 것으로 보고 선다(앞으로 갈 때)
TOTAL_MAX_M = 0.8
STEPS_MAX = 4
TURN_MIN_DEG, TURN_MAX_DEG = 20, 180
EITHER_WAY_DEG = 160  # 이보다 크게 돌면 로봇이 어느 쪽으로 돌지 모른다: 양쪽을 다 본다
LAG_RAD, LAG_M = 0.15, 0.10  # 이만큼 덜 돈 채 떠나, 앞보기 거리쯤 가는 동안 마저 돈다
EASE_M = 0.05  # 휘는 전진에서 로봇이 미리 도는 만큼(앞보기 10 cm의 절반 = 도착으로 보는 거리)
BEND_R_M = 0.15  # 휘는 반지름의 하한(follower의 앞보기 0.10 m보다 크게)
BEND_MIN_DEG = 5
SAMPLE_M, SAMPLE_RAD = 0.01, math.radians(6)
SUGGEST_FORWARD_M = 0.25
# 보기로 내는 조금 휘는 후진(m, 도): 좁은 틈에서는 25도를 휘면 닿고 10 ~ 20도라야 나온다(12-24 지그재그 자리)
SLIGHT = ((0.10, 10), (0.10, 20), (0.13, 10), (0.13, 20))
AHEAD, AHEAD_SLIGHT = (0.10, 0.15, 0.20, 0.25), ((0.15, 10), (0.20, 10), (0.25, 10), (0.15, 20), (0.20, 20), (0.25, 20))

_SIDE = {"left": 1.0, "right": -1.0}  # 앞(코)이 도는 쪽. 후진하면서 left면 꼬리는 오른쪽으로 간다
_GO = re.compile(r"(back|forward) (\d*\.?\d+) ?m?(?: (left|right) (\d+(?:\.\d+)?) ?(?:deg|degrees)?)?")
_TURN = re.compile(r"turn (left|right) (\d+(?:\.\d+)?) ?(?:deg|degrees)?")
HOW = ("write steps like 'back 0.08', 'back 0.10 left 30', 'forward 0.25 right 40' or 'turn left 90; forward 0.25', "
       "separated by ';'")


@dataclass(frozen=True)
class Leg:
    """로봇에 보내는 goal 하나: 제자리에서 turn만큼 돈 뒤 m만큼 가며 bend만큼 휜다(라디안, + = 코가 왼쪽)."""
    way: int  # 1 앞, -1 뒤
    m: float
    bend: float = 0.0
    turn: float = 0.0

    def __str__(self) -> str:
        go = f"{'forward' if self.way > 0 else 'back'} {self.m:.2f}{_side(self.bend)}"
        return f"turn{_side(self.turn)}; {go}" if self.turn else go


def _side(angle: float) -> str:
    return f" {'left' if angle > 0 else 'right'} {round(abs(math.degrees(angle)))}" if angle else ""


# ---- 글 <-> 단계 ----
def parse(text: str) -> tuple:
    """글을 Leg들로. 로봇이 못 하는 것이면 까닭을 담은 ValueError(모델이 읽는다)."""
    parts = [" ".join(p.split()) for p in str(text).lower().split(";") if p.strip()]
    if not 1 <= len(parts) <= STEPS_MAX:
        raise ValueError(f"give 1 to {STEPS_MAX} steps; {HOW}")
    legs, turn = [], 0.0
    for part in parts:
        if got := _TURN.fullmatch(part):
            if turn:
                raise ValueError("two turns in a row; give one")
            deg = round(float(got[2]))  # 고쳐 적는 글(write)과 같은 값으로 검사한다
            if not TURN_MIN_DEG <= deg <= TURN_MAX_DEG:
                raise ValueError(f"a turn on the spot is {TURN_MIN_DEG} to {TURN_MAX_DEG} degrees; for less, bend while "
                                 "driving, like 'forward 0.25 left 20'")
            turn = _SIDE[got[1]] * math.radians(deg)
            continue
        got = _GO.fullmatch(part)
        if got is None:
            raise ValueError(f"cannot read '{part[:40]}'; {HOW}")
        way, m = (1 if got[1] == "forward" else -1), round(float(got[2]), 2)
        low, high = (FORWARD_MIN_M, FORWARD_MAX_M) if way > 0 else (BACK_UP_MIN_M, BACK_UP_MAX_M)
        if not low <= m <= high:
            raise ValueError(f"one {got[1]} step is {low:g} to {high:g} m")
        deg = round(float(got[4])) if got[3] else 0
        bend = _SIDE[got[3]] * math.radians(deg) if deg >= BEND_MIN_DEG else 0.0
        if abs(bend) > m / BEND_R_M + 1e-9:
            raise ValueError(f"{m:g} m can bend at most {math.floor(math.degrees(m / BEND_R_M))} degrees")
        if turn and (way < 0 or bend):
            raise ValueError("after a turn on the spot the robot drives straight forward; to back up at an angle, bend "
                             "while backing, like 'back 0.10 left 30'")
        legs.append(Leg(way, m, bend, turn))
        turn = 0.0
    if turn:
        raise ValueError("a turn needs a forward step after it, like 'turn left 90; forward 0.25'")
    if sum(leg.m for leg in legs) > TOTAL_MAX_M + 1e-9:
        raise ValueError(f"all steps together go at most {TOTAL_MAX_M:g} m")
    return tuple(legs)


def write(legs) -> str:
    return "; ".join(str(leg) for leg in legs)


# ---- 단계가 지나는 자세 ----
def shape(leg: Leg) -> list:
    """떠나는 몸 기준 자세 (앞 m, 왼쪽 m, 돈 rad)의 차례. 제자리에서 도는 동안도 든다. 끝은 road의 끝과 같다."""
    turns = [leg.turn]
    if abs(leg.turn) > math.radians(EITHER_WAY_DEG):
        turns.insert(0, leg.turn - math.copysign(math.tau, leg.turn))
    out = [(0.0, 0.0, a) for turn in turns for a in _angles(0.0, turn)] if leg.turn else []
    way = road(leg)
    if leg.turn:
        lag = math.copysign(LAG_RAD, leg.turn)
        for x, y, a in way[1:]:
            out += [(x, y, b) for b in _angles(a - lag * max(0.0, 1.0 - math.hypot(x, y) / LAG_M), a)]
        return out
    if leg.way < 0 or not leg.bend:
        return way
    early = leg.bend * min(1.0, EASE_M / leg.m)
    for x, y, a in way:
        ahead = min(a + early, leg.bend) if leg.bend > 0 else max(a + early, leg.bend)
        out += [(x, y, b) for b in _angles(a, ahead)]
    return out


def _angles(start: float, end: float) -> list:
    n = max(1, math.ceil(abs(end - start) / SAMPLE_RAD))
    return [start + (end - start) * k / n for k in range(n + 1)]


def road(leg: Leg) -> list:
    """돌고 난 뒤 가는 길만(떠나는 몸 기준)."""
    n = max(1, math.ceil(leg.m / SAMPLE_M))
    c, s, out = math.cos(leg.turn), math.sin(leg.turn), []
    for k in range(n + 1):
        d, a = leg.way * leg.m * k / n, leg.bend * k / n
        if leg.bend:
            r = leg.way * leg.m / leg.bend
            x, y = r * math.sin(a), r * (1.0 - math.cos(a))
        else:
            x, y = d, 0.0
        out.append((x * c - y * s, x * s + y * c, leg.turn + a))
    return out


def place(pose, rel) -> tuple:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + rel[0] * c - rel[1] * s, y + rel[0] * s + rel[1] * c, math.remainder(yaw + rel[2], math.tau))


def stops(pose, legs) -> list:
    """legs를 다 달려 설 자리. 앞으로 가며 끝나면 SHORT_M 덜 가서 서는 자리도 함께 준다."""
    for leg in legs:
        start, pose = pose, place(pose, road(leg)[-1])
    return [pose] if leg.way < 0 else [pose, place(start, road(replace(leg, m=leg.m - SHORT_M, bend=leg.bend * (1 - SHORT_M / leg.m)))[-1])]


def body_frame(pose, at) -> tuple:
    """지도 자세 at을 pose에 선 몸 기준으로."""
    dx, dy = at[0] - pose[0], at[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (dx * c + dy * s, -dx * s + dy * c, math.remainder(at[2] - pose[2], math.tau))


def standing(f, pose):
    """같은 둘레에서 로봇만 pose로 옮긴 Frame."""
    return replace(f, pose=tuple(pose), near=None if f.near is None else f.near.at(pose))


# ---- 관제 검사: 단계마다 떠나는 자리에서 다시 재서, 몸이 지나는 모든 자리를 본다 ----
def check(f, legs, inside_held) -> str:
    """되면 빈 글, 안 되면 어느 단계가 왜 안 되는지."""
    for leg in legs:
        rel = shape(leg)
        path = [place(f.pose, q) for q in rel]
        why = _leg_trouble(f, path, inside_held) or (UNKNOWN_NEAR if f.near is None else f.near.sweep(rel))
        if why:
            return f"'{leg}': {why}{facts.explain(f, rel) if f.facts and 'the body' in why else ''}"
        f = standing(f, path[-1])
    return ""


def way(legs) -> list:
    """legs가 지나는 모든 자세: (단계 번호, 그 단계에서 간 m, 떠나는 몸 기준 자세)."""
    out, start = [], (0.0, 0.0, 0.0)
    for n, leg in enumerate(legs, 1):
        gone, last = 0.0, (0.0, 0.0)
        for q in shape(leg):
            gone, last = gone + math.dist(last, q[:2]), q[:2]
            out.append((n, gone, place(start, q)))
        start = place(start, road(leg)[-1])
    return out


def _leg_trouble(f, path, inside_held) -> str:
    if not in_keepout(f.site, *f.xy) and any(in_keepout(f.site, *q[:2]) for q in path):
        return "it enters a keepout zone"
    if not all(inside_held(f.site, f.held, a[:2], b[:2]) for a, b in zip(path, path[1:], strict=False)):
        return f"it leaves the zones it holds {list(f.held)}"
    if not f.scene.path_ok([q[:2] for q in path], nearer=NEARER_M):
        return "the body would touch a shelf, a wall, a robot or a person"
    # 위의 검사는 몸을 원으로 보아 도는 모서리를 모르고, costmap에는 곁의 진열대가 없을 수 있다
    if known_map.comes_closer(f.site, f.pose, path, TOUCH_M, NEARER_M):
        return "a corner of the body would touch a shelf or a wall, or get closer to one it may already touch"
    return ""


# ---- 보기: 지금 자리에서 관제 검사를 통과한 움직임 몇 가지(모델은 이 밖의 것도 짤 수 있다) ----
def suggest(f, inside_held, can_turn) -> list:
    """곧은 후진 · 휘는 후진(양쪽, 조금 휘는 것과 많이 휘는 것) · 옆으로 비켜 서기 · 같은 쪽으로 두 번에 나눠 휘기 · 곧은 전진 ·
    조금 휘는 전진(양쪽) · 돌아서 가기. 끝 자세와 거기서 한 바퀴 돌 수 있는지를 함께 준다(앞으로 끝나는 것은 5 cm 덜 가서 서도 되는지까지)."""
    if f.near is None:
        return []
    f = replace(f, facts=False)  # 되는지만 본다: 안 되는 까닭은 쓰지 않는다

    def tried(text):
        legs = parse(text)
        if check(f, legs, inside_held):
            return None
        ends = stops(f.pose, legs)
        x, y, yaw = ends[0]
        return {"steps": text, "end": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(yaw))},
                "can_turn_after": all(can_turn(standing(f, q)) for q in ends)}

    def first(texts):
        """돌 자리가 나는 첫 보기, 없으면 되는 것 가운데 마지막."""
        best = None
        for text in texts:
            got = tried(text)
            if got is None:
                continue
            best = got
            if got["can_turn_after"]:
                break
        return best
    back = first(f"back {m:.2f}" for m in (0.04, 0.06, 0.08, 0.11, 0.15))
    out = [back]
    for side, other in (("left", "right"), ("right", "left")):
        out.append(first(f"back {m:.2f} {side} {deg}" for m, deg in SLIGHT))
        out.append(first(f"back {m:.2f} {side} {deg}" for m, deg in ((0.08, 25), (0.12, 40))))
        out.append(first(f"back {m:.2f} {side} {deg}; back 0.10 {side} {more}" for more in (10, 20) for m, deg in SLIGHT))
        out.append(first(f"back {m:.2f} {side} {deg}; back {m:.2f} {other} {deg}" for m, deg in ((0.08, 25), (0.12, 40))))
    out.append(first(f"forward {m:.2f}" for m in AHEAD))
    out += [first(f"forward {m:.2f} {side} {deg}" for m, deg in AHEAD_SLIGHT) for side in _SIDE]
    start = "" if can_turn(f) else f"{back['steps']}; " if back and back["can_turn_after"] else None
    if start is not None:
        turns = [tried(f"{start}turn {side} {deg}; forward {SUGGEST_FORWARD_M:.2f}")
                 for deg in (45, 90, 135) for side in _SIDE]
        goal = f.goal or {}
        to_goal = (lambda t: math.dist((t["end"]["x"], t["end"]["y"]), (goal["x"], goal["y"]))) if "x" in goal else None
        turns = [t for t in turns if t]
        out += sorted(turns, key=to_goal)[:3] if to_goal else turns[:3]
    return [t for t in out if t]
