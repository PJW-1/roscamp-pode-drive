# ---- 판단 하나 동안 얼려 둔 모습(Frame), 에이전트에 보낼 상태(snapshot), 도구 검사 창구(FrozenGateway) ----
# 도구는 에이전트 쪽 스레드에서 불린다. 그래서 관제의 살아 있는 상태를 읽지 않고, 판단을 시작할 때 얼린 Frame만 본다.
# 검사를 통과한 행동은 chosen에 하나만 담고, 실제 명령은 관제 틱이 낸다(움직임은 모두 관제를 거친다).
from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field

from fleet_core.fleet_map.keepout import in_keepout
from fleet_core.fleet_map.model import SHARED

from . import aside, drive, facts, known_map, pair
from .contract import (
    ACCEPTED,
    BACK_UP,
    BACK_UP_MAX_M,
    BACK_UP_MIN_M,
    CANDIDATES_MAX,
    DETOUR,
    DRIVE,
    MAKE_WAY,
    MAKE_WAY_TO,
    MOVE_TO,
    MOVE_TO_MAX_M,
    PARKING,
    REJECTED,
    RELOCALIZE,
    RL_ESCAPE,
    STEPS,
    UNAVAILABLE,
    UNKNOWN_NEAR,
    WAIT,
    WAIT_MAX_S,
    WAIT_MIN_S,
    Action,
    ActionResult,
)
from .geometry import Scene, clearance, free_points, keepout_exit
from .local_map import BODY_REACH_M, NEARER_M, TOUCH_M

INSIDE_TOL_M = 0.01  # 쥔 구역 밖 허용(머리 없는 세계의 불변식과 같다)
SAMPLE_M = 0.02
BACK_MARGIN_M = 0.01  # 후진 거리에 더해 비어 있어야 할 여유
# rl_escape를 켰을 때만 모델에 보내는 사실(results/2026-12-23/rl_escape_gz 6절의 금지 구역 20자세, 규칙 켬)
ESCAPE_FACTS = ("a learned policy drives for at most 5 s, about 1 s when it works; it is only for a robot inside a keepout that "
                "does not stand against a shelf: in simulation it got free in 17 of 20 keepout spots and touched something in the "
                "other 3; if it does not get free the rules take over and you are not asked again")
# 행동 뒤 원래 길을 다시 보내려면 제자리에서 돌 때 이만큼 남아야 한다. 길을 다시 보낸 24번을 참 자세로 재니
# 돌다가 진열대에 닿은 자리의 여유는 -1.5 cm였고, 3.6 cm부터는 모두 돌고도 닿지 않았다. 그 사이의 표본은 없다
# (results/2026-12-22/agent_gz README 8.3). turn_room은 칸 크기 때문에 실제보다 0 ~ 1.8 cm 좁게 잰다
TURN_ROOM_M = 0.005
LITTLE_M = 0.02  # 비켜 주는 로봇이 가는 길의 여유가 이보다 작을 때만 모델에 알린다(agent_facts)
DOUBT_M = 0.02  # 보고 자세의 몸이 진열대 · 벽에 이보다 깊이 겹치면 위치를 의심한다(사용자 지시 12-24)
TURN_STEP_M = 0.01  # 몇 cm 물러나면 돌 수 있는지 이 간격으로 찾는다
MAKE_WAY_REACH_M = 1.2  # 이 안의 로봇만 비키게 한다
ASIDES_MAX = 2  # 한 막힘에서 다른 로봇을 붙어 서게 하는 횟수(시도 수에는 세지 않으므로 따로 묶는다)
PATH_AHEAD = 6  # 다른 로봇 길에서 보낼 점 수
PEOPLE_MAX = 6  # 모델에 보내는 추적 결과 수(판정과 도구 검사는 자르지 않은 목록을 쓴다)


@dataclass(frozen=True)
class Other:
    name: str
    x: float
    y: float
    state: str  # 로봇이 보고한 주행 상태
    phase: str  # 관제 단계
    goal: str  # 관제 goal 종류("" = 없음)
    fault: str
    held_by_agent: bool
    path: tuple = ()
    body_m: float = 0.085
    yaw: float = 0.0


@dataclass(frozen=True)
class Frame:
    robot: str
    role: str  # transport | cleaner
    pose: tuple  # (x, y, yaw)
    zone: str
    held: tuple  # 이 로봇이 쥔 구역
    site: object
    scene: Scene
    others: tuple  # Other
    trigger: str
    still_s: float = 0.0
    failure: str = ""
    same_failures: int = 0
    goal: dict | None = None
    blocker: dict | None = None  # 로봇이 보고한 장애물 점 {x, y, kind}
    carrying: tuple = ()
    tried: tuple = ()
    pose_spread_m: float | None = None
    rl_policy: str = ""
    relocalize: bool = True
    people: tuple = ()  # 로봇 카메라가 본 것(vision/tracks): people_near()가 만든 사전들
    near: object = None  # local_map.NearView(로봇의 local costmap)나, 물을 때는 SteadyView(여러 장). 없거나 오래됐으면 None = 모름
    # ---- RL 탈출(rl_escape)만 쓴다 ----
    ahead: tuple = ()  # 다음 목표들의 (x, y), 가까운 것부터
    sees_people: bool = False  # 이 로봇의 카메라 추적이 지금 오고 있다
    lost: bool = False  # 보고 자세가 지도와 안 맞는다
    # ---- 다른 로봇을 붙어 서게 하기(make_way의 left · right)만 쓴다 ----
    asides: dict = field(default_factory=dict)  # 비켜 줄 수 있는 로봇의 이름 -> 그 로봇의 Frame
    asides_left: int = ASIDES_MAX
    pair: bool = False  # make_way가 두 로봇의 단계도 받는다(agent_pair)
    facts: bool = False  # 곁의 물체 · 검사가 봐주는 거리 · 거절된 까닭을 숫자로 알려 준다(agent_facts)

    @property
    def xy(self) -> tuple:
        return self.pose[:2]


# ---- 에이전트에 보낼 상태 ----
def snapshot(f: Frame) -> dict:
    x, y, yaw = f.pose
    clear = room_around(f)
    inside = in_keepout(f.site, x, y)

    def can_go(px, py):
        return _check_move(f, px, py) is None
    snap = {
        "robot": f.robot, "role": f.role, "trigger": f.trigger, "still_s": round(f.still_s, 1),
        "failure": f.failure, "same_failures": f.same_failures,
        "pose": {"x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(yaw), 1)},
        "zone": f.zone, "goal": f.goal, "clearance_m": clear, "around_m": f.near and f.near.around(_robots(f)),
        "blockers": blockers(f),
        "in_keepout": inside, "keepout_exit": keepout_exit(f.site, f.pose, can_go) if inside else None,
        "free_points": free_points(f.pose, can_go), "turn_in_place": turn_in_place(f),
        "moves": drive.suggest(f, inside_held, can_turn),
        "pose_doubt": pose_doubt(f), "pose_spread_m": f.pose_spread_m,
        "others": [{"robot": o.name, "x": round(o.x, 3), "y": round(o.y, 3), "yaw_deg": round(math.degrees(o.yaw), 1),
                    "state": o.state, "phase": o.phase, "fault": o.fault, "path_ahead": [list(p) for p in o.path]}
                   for o in f.others],
        "carrying": list(f.carrying), "tried": [dict(t) for t in f.tried],
        "people": [dict(p) for p in f.people[:PEOPLE_MAX]],
        "camera": None,  # 관제에는 카메라 영상이 오지 않는다(추적 결과만 people로 온다)
    }
    if f.pair:  # 다른 로봇에게도 막힌 로봇의 moves처럼, 그 로봇의 둘레에서 검사를 통과한 움직임 보기
        for told in snap["others"]:
            name = told["robot"]
            ready = f.asides_left > 0 and _may_ask(f, name) is None and not f.asides[name].lost
            told["moves"] = drive.suggest(f.asides[name], inside_held, can_turn) if ready else []
    if f.facts:  # 끄면 상태가 전과 같다
        snap["what_happened"], snap["near_things"] = facts.what_happened(f), facts.near_things(f)
        snap["turn_in_place"]["short_m"] = _short_m(f)
        if f.goal and "x" in f.goal:
            snap["goal"] = {**f.goal, **facts.from_body(f.pose, f.goal["x"], f.goal["y"])}
        for told in snap["others"]:
            if told["robot"] in f.asides:
                told["near_things"] = facts.near_things(f.asides[told["robot"]])
    if f.rl_policy:  # 끄면 상태가 지금과 같다
        bad = _check_escape(f)
        snap["rl_escape"] = {"fits_now": bad is None, "why_not": bad.detail if bad else None, "facts": ESCAPE_FACTS}
    return snap


def room_around(f: Frame) -> dict:
    """앞뒤좌우 여유. 로봇의 local costmap과 관제가 아는 것(다른 로봇은 몸 모양까지) 가운데 가까운 쪽. 지도를 모르면 None(모름)."""
    known = clearance(f.scene, f.pose)
    if f.near is None:
        return dict.fromkeys(known)
    return {name: min(room, known[name]) for name, room in f.near.clearance(_robots(f)).items()}


def _robots(f: Frame) -> list:
    return [(o.x, o.y, o.yaw) for o in f.others]


# ---- 제자리 회전: 지금 되는가, 안 되면 얼마나 곧게 물러나야 하는가 ----
def turn_in_place(f: Frame) -> dict:
    """now는 지금 한 바퀴 돌 자리가 있는가(지도를 모르면 None)."""
    now, back = can_turn(f), None
    if now is False:
        for k in range(round(BACK_UP_MIN_M / TURN_STEP_M), round(BACK_UP_MAX_M / TURN_STEP_M) + 1):
            d = round(k * TURN_STEP_M, 2)
            if _check_back(f, d) is not None:
                break  # 여기까지 못 물러나면 더 멀리도 못 간다
            if can_turn(drive.standing(f, (*back_point(f.pose, d), f.pose[2]))):
                back = d
                break
    return {"now": now, "back_up_m": back}


def can_turn(f: Frame) -> bool | None:
    room = turn_room(f.site, f.near)
    return None if room is None else room >= TURN_ROOM_M


def _short_m(f: Frame) -> float | None:
    """지금 자리에서 한 바퀴 돌기에 모자란 거리(되면 0). 둘레를 모르면 None."""
    room = turn_room(f.site, f.near)
    return None if room is None else math.ceil(max(0.0, TURN_ROOM_M - room) * 1000) / 1000


def turn_room(site, near) -> float | None:
    """제자리에서 한 바퀴 돌 때 몸 둘레에 남는 거리: 보이는 것과 지도의 진열대 · 벽 가운데 좁은 쪽. 둘레를 모르면 None."""
    room = None if near is None else near.turn_room()
    return None if room is None else min(room, known_map.turn_room(site, near.pose[:2]))


def blockers(f: Frame) -> list:
    out, (x, y, yaw) = [], f.pose
    if f.blocker is not None:
        bx, by = f.blocker["x"], f.blocker["y"]
        near = min(f.others, key=lambda o: math.dist((o.x, o.y), (bx, by)), default=None)
        if near is not None and math.dist((near.x, near.y), (bx, by)) <= near.body_m + 0.1:
            out.append({"kind": "robot", "robot": near.name, "x": round(near.x, 3),
                        "y": round(near.y, 3), "dist_m": round(math.dist((x, y), (near.x, near.y)), 3)})
        else:
            kind = f.blocker.get("kind") or "unknown"
            item = {"kind": kind, "x": round(bx, 3), "y": round(by, 3),
                    "dist_m": round(math.dist((x, y), (bx, by)), 3)}
            seen = _track_at(f.people, bx, by, kind)
            if seen is not None:
                item["moving"] = seen["moving"]  # 같은 것을 카메라 추적이 보고 있다
            out.append(item)
    if in_keepout(f.site, x, y):
        out.append({"kind": "keepout", "x": round(x, 3), "y": round(y, 3), "dist_m": 0.0})
    for o in f.others:
        gap = math.dist((x, y), (o.x, o.y))
        ahead = (o.x - x) * math.cos(yaw) + (o.y - y) * math.sin(yaw)
        if gap <= 0.5 and ahead > 0 and not any(b.get("robot") == o.name for b in out):
            out.append({"kind": "robot", "robot": o.name, "x": round(o.x, 3), "y": round(o.y, 3),
                        "dist_m": round(gap, 3)})
    return out


TRACK_MATCH_M = 0.35  # 로봇이 보고한 장애물 점과 추적 결과를 같은 것으로 보는 거리
MOVING_MPS = 0.2  # 이보다 빠르면 움직이는 것으로 본다
REACH_M = 2.5  # 이 안의 추적 결과만 상태에 넣는다
WAY_AHEAD_M, WAY_SIDE_M = 1.0, 0.3  # 로봇 앞 길(몸 기준 앞 · 옆)


def _track_at(people, x: float, y: float, kind: str):
    near = [p for p in people if p.get("valid") and (kind in ("", "unknown") or p.get("kind") == kind)
            and math.dist((p["x"], p["y"]), (x, y)) <= TRACK_MATCH_M]
    return min(near, key=lambda p: math.dist((p["x"], p["y"]), (x, y)), default=None)


def people_near(pose, tracks, now: float, stale_s: float = 1.0) -> tuple:
    """추적 결과(로봇마다 (받은 시각, vision/tracks 사전))를 막힌 로봇 기준의 상태 항목으로 바꾼다.
    값이 오래됐거나(stale_s) map 좌표가 아니거나 추적이 아직 유효하지 않으면 valid False로 남긴다."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    def body(px, py):
        dx, dy = px - x, py - y
        return dx * c + dy * s, -dx * s + dy * c

    def in_way(ahead, side):
        return 0.0 < ahead <= WAY_AHEAD_M and abs(side) <= WAY_SIDE_M
    out = []
    for robot, (at, data) in sorted(tracks.items()):
        fresh = tracks_fresh((at, data), now, stale_s)
        items = data.get("tracks")
        for t in items if isinstance(items, list) else ():
            try:
                px, py = float(t["x"]), float(t["y"])
                vx, vy = float(t.get("vx", 0.0)), float(t.get("vy", 0.0))
                x2, y2 = float(t.get("x2", px + 2.0 * vx)), float(t.get("y2", py + 2.0 * vy))
                age = float(t.get("age_s", 0.0) or 0.0)
            except (AttributeError, KeyError, TypeError, ValueError):
                continue  # 칸이 틀린 추적 하나는 건너뛴다(관제 틱을 멈추지 않게)
            if not all(math.isfinite(v) for v in (px, py, vx, vy, x2, y2, age)):
                continue
            gap = math.dist((x, y), (px, py))
            if gap > REACH_M:
                continue
            ahead, side = body(px, py)
            ahead2, side2 = body(x2, y2)
            speed = math.hypot(vx, vy)
            out.append({"kind": str(t.get("kind") or "unknown"), "seen_by": robot,
                        "x": round(px, 3), "y": round(py, 3), "vx": round(vx, 3), "vy": round(vy, 3),
                        "speed": round(speed, 3), "x2": round(x2, 3), "y2": round(y2, 3),
                        "valid": fresh and bool(t.get("valid")), "moving": speed >= MOVING_MPS,
                        "dist_m": round(gap, 3), "ahead_m": round(ahead, 3), "side_m": round(side, 3),
                        "in_way_now": in_way(ahead, side), "in_way_2s": in_way(ahead2, side2),
                        "age_s": round(max(0.0, now - at) + max(0.0, age), 2)})
    out.sort(key=lambda p: (not p["valid"], p["dist_m"]))
    return tuple(out)


def tracks_fresh(track, now: float, stale_s: float = 1.0) -> bool:
    """로봇 하나의 추적 묶음 (받은 시각, 사전)이 지금 쓸 수 있는가. 사람이 없다는 것도 이때만 안다."""
    if track is None:
        return False
    at, data = track
    return (now - at) <= stale_s and data.get("frame") == "map" and bool(data.get("valid", True))


def pose_doubt(f: Frame) -> bool:
    """보고 자세의 몸(Nav2 발자국 그대로)이 진열대나 경기장 벽에 DOUBT_M 넘게 겹치면 자세를 의심한다. 몸을 원으로 보면 진열대에
    나란히 붙어 선 로봇은 위치가 맞아도 늘 의심이었고(12-24), 보통의 위치 오차(1 ~ 1.7 cm)로도 이만큼은 겹쳐 보인다."""
    return known_map.gap(f.site, f.pose) < -DOUBT_M


# ---- 도구 검사 창구 ----
@dataclass
class FrozenGateway:
    frame: Frame
    _lock: threading.Lock = field(default_factory=threading.Lock)
    _open: bool = True
    chosen: Action | None = None
    calls: list = field(default_factory=list)  # (도구, 값, 결과, 까닭)
    _short: list = field(default_factory=list)  # (모자란 m, 행동): 충돌 검사는 통과했지만 다 움직여도 막힌 로봇이 돌 자리가 안 나는 답

    def close(self) -> None:
        with self._lock:
            self._open = False

    def least_short(self) -> tuple | None:
        """받아들인 답 없이 끝난 물음에서 쓸 것: 돌 자리만 모자란 답 가운데 가장 덜 모자란 것 (모자란 m, 행동). 없으면 None."""
        with self._lock:
            return None if self.chosen is not None else min(self._short, key=lambda one: one[0], default=None)

    def _answer(self, tool: str, args: dict, result: ActionResult, short: float = 0.0) -> ActionResult:
        with self._lock:
            if not self._open:
                result = ActionResult(REJECTED, "this decision is closed")
            elif result.ok and self.chosen is not None:
                result = ActionResult(REJECTED, "an action was already accepted for this decision")
            elif result.ok:
                self.chosen = Action(tool, dict(args))
            elif short:
                self._short.append((short, Action(tool, dict(args))))
            self.calls.append((tool, dict(args), result.status, result.detail))
        return result

    def _mine(self, robot: str) -> ActionResult | None:
        if robot != self.frame.robot:
            return ActionResult(REJECTED, f"only {self.frame.robot} may be moved in this decision")
        return None

    # ---- 후진: 온 쪽으로 곧게, retreat 속도로 ----
    def back_up(self, robot: str, distance_m: float) -> ActionResult:
        args = {"distance_m": distance_m}
        bad = self._mine(robot) or _check_back(self.frame, distance_m)
        return self._answer(BACK_UP, args, bad or ActionResult(ACCEPTED, f"backs {distance_m:.2f} m"))

    def move_to(self, robot: str, x: float, y: float) -> ActionResult:
        args = {"x": x, "y": y}
        bad = self._mine(robot) or _check_move(self.frame, x, y)
        return self._answer(MOVE_TO, args, bad or ActionResult(ACCEPTED, f"goes to ({x:.2f}, {y:.2f})"))

    # ---- 직접 짠 짧은 움직임: 모든 단계를 지금 검사한다 ----
    def drive(self, robot: str, steps: str) -> ActionResult:
        bad = self._mine(robot)
        if bad is None:
            try:
                legs = drive.parse(steps)
            except ValueError as exc:
                return self._answer(DRIVE, {"steps": str(steps)}, ActionResult(REJECTED, str(exc)))
            steps = drive.write(legs)
            why = drive.check(self.frame, legs, inside_held)
            bad = ActionResult(REJECTED, why) if why else None
        return self._answer(DRIVE, {"steps": steps}, bad or ActionResult(ACCEPTED, f"drives '{steps}'"))

    def wait(self, robot: str, seconds: float) -> ActionResult:
        args = {"seconds": seconds}
        bad = self._mine(robot)
        if bad is None and not (WAIT_MIN_S <= seconds <= WAIT_MAX_S):
            bad = ActionResult(REJECTED, f"seconds must be {WAIT_MIN_S:g} to {WAIT_MAX_S:g}")
        return self._answer(WAIT, args, bad or ActionResult(ACCEPTED, f"waits {seconds:.0f} s"))

    def make_way(self, robot: str, other: str, to: str, steps: str = "", stuck_steps: str = "") -> ActionResult:
        args = {"other_robot": other, "to": to, **({"steps": steps} if steps else {}), **({"stuck_steps": stuck_steps} if stuck_steps else {})}
        bad = self._mine(robot) or _check_make_way(self.frame, other, to, steps, stuck_steps)
        if bad is None and to == STEPS:  # 고쳐 적은 글로 남긴다(drive와 같다)
            args.update({n: drive.write(drive.parse(args[n])) for n in ("steps", "stuck_steps") if n in args})
            if (short := _turn_short(self.frame, args)) > 0.0:
                bad = ActionResult(REJECTED, f"nothing moved: after these steps {robot} would have no room to turn on the spot ({math.ceil(short * 1000) / 10:.1f} cm short){_why_short(self.frame, args)}")
                return self._answer(MAKE_WAY, args, bad, short)
        return self._answer(MAKE_WAY, args, bad or ActionResult(ACCEPTED, _way_made(self.frame, args)))

    # ---- 후보를 계산만 해 본다(agent_facts). 고르지 않으므로 chosen · calls에 남기지 않는다 ----
    def test_moves(self, robot: str, candidates: list) -> str:
        with self._lock:
            if not self._open:
                return "this decision is closed"
        if self._mine(robot) is not None or not 1 <= len(candidates) <= CANDIDATES_MAX:
            return f"give 1 to {CANDIDATES_MAX} candidates for {self.frame.robot}"
        return "\n".join(f"{n}. {_tested(self.frame, one)}" for n, one in enumerate(candidates, start=1))

    def relocalize(self, robot: str) -> ActionResult:
        bad = self._mine(robot)
        if bad is None and not self.frame.relocalize:
            bad = ActionResult(UNAVAILABLE, "relocalization is not wired for this robot")
        return self._answer(RELOCALIZE, {}, bad or ActionResult(ACCEPTED, "asks AMCL to update in place"))

    def rl_escape(self, robot: str) -> ActionResult:
        bad = self._mine(robot) or _check_escape(self.frame)
        return self._answer(RL_ESCAPE, {}, bad or ActionResult(ACCEPTED, "the learned policy steers for a few seconds"))

    # ---- 돌아가기: 관제 룰의 막힘 표시와 다른 길 찾기를 지금 쓴다 ----
    def detour(self, robot: str) -> ActionResult:
        bad = self._mine(robot)
        if bad is None and self.frame.goal is None:
            bad = ActionResult(REJECTED, "the robot has no way ahead to give up")
        return self._answer(DETOUR, {}, bad or ActionResult(ACCEPTED, "marks this way blocked, takes another"))


def back_point(pose, distance_m: float) -> tuple:
    x, y, yaw = pose
    return (x - distance_m * math.cos(yaw), y - distance_m * math.sin(yaw))


def inside_held(site, held, a, b) -> bool:
    if not held:
        return False
    n = max(1, int(math.ceil(math.dist(a, b) / SAMPLE_M)))
    for k in range(n + 1):
        px, py = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
        if min(site.distance_to_zone(px, py, z) for z in held) > INSIDE_TOL_M:
            return False
    return True


def _check_back(f: Frame, d: float) -> ActionResult | None:
    if not (BACK_UP_MIN_M <= d <= BACK_UP_MAX_M):
        return ActionResult(REJECTED, f"distance_m must be {BACK_UP_MIN_M:g} to {BACK_UP_MAX_M:g}")
    trouble = UNKNOWN_NEAR if f.near is None else f.near.back(d)
    if trouble:
        return ActionResult(REJECTED, f"backing {d:.2f} m: {trouble}")
    room = clearance(f.scene, f.pose)["back"]
    if room < d + BACK_MARGIN_M:
        return ActionResult(REJECTED, f"only {room:.2f} m is free behind")
    back = [(*back_point(f.pose, d * k / 10), f.pose[2]) for k in range(1, 11)]
    if not f.scene.sweep_ok(f.xy, back_point(f.pose, d), nearer=NEARER_M) \
            or known_map.comes_closer(f.site, f.pose, back, TOUCH_M, NEARER_M):
        return ActionResult(REJECTED, f"the body would touch something beside the way back within {d:.2f} m")
    if not inside_held(f.site, f.held, f.xy, back_point(f.pose, d)):
        return ActionResult(REJECTED, f"backing {d:.2f} m leaves the zones it holds {list(f.held)}")
    return None


def move_mode(f: Frame, x: float, y: float) -> str:
    """nav_goal은 넓은 구역(SHARED)을 쥐었을 때만. 아니면 곧은 follow_path.
    금지 구역 안에서는 Nav2 계획기가 출발하지 못하므로 넓은 구역이라도 곧은 follow_path로 나간다."""
    if in_keepout(f.site, *f.xy):
        return "follow_path"
    zone = f.site.zone_at(x, y)
    if zone is not None and zone in f.held and f.site.zones[zone].kind == SHARED:
        return "nav_goal"
    return "follow_path"


def turning(pose, heading: float) -> list:
    """제자리에서 heading까지 가까운 쪽으로 도는 동안의 자세들."""
    turn = math.remainder(heading - pose[2], math.tau)
    n = max(1, math.ceil(abs(turn) / drive.SAMPLE_RAD))
    return [(pose[0], pose[1], pose[2] + turn * k / n) for k in range(n + 1)]


def _check_move(f: Frame, x: float, y: float) -> ActionResult | None:
    gap = math.dist(f.xy, (x, y))
    if not (math.isfinite(x) and math.isfinite(y)) or gap > MOVE_TO_MAX_M:
        return ActionResult(REJECTED, f"the point must be within {MOVE_TO_MAX_M:g} m (it is {gap:.2f} m)")
    if gap < 0.03:
        return ActionResult(REJECTED, "the point is where the robot already stands")
    if in_keepout(f.site, x, y):
        return ActionResult(REJECTED, "the point is inside a keepout zone")
    if not f.scene.fits((x, y)):
        return ActionResult(REJECTED, "the robot body does not fit at that point")
    # 곧은 길은 Nav2가 달리는 넓은 구역에서도 본다: 진열대 너머 점을 고르면 로봇이 멀리 돌아가거나 길을 못 찾는다
    if not inside_held(f.site, f.held, f.xy, (x, y)):
        return ActionResult(REJECTED, f"the straight line leaves the zones it holds {list(f.held)}")
    heading = math.atan2(y - f.pose[1], x - f.pose[0])
    if f.scene.ray(f.pose[0], f.pose[1], heading) + 0.005 < gap - f.scene.body_m:
        return ActionResult(REJECTED, "something blocks the straight line to that point")
    if not f.scene.sweep_ok(f.xy, (x, y)):
        return ActionResult(REJECTED, "the body would touch something beside the straight line")
    trouble = UNKNOWN_NEAR if f.near is None else f.near.go(x, y)
    if not trouble and known_map.comes_closer(f.site, f.pose, turning(f.pose, heading), TOUCH_M, NEARER_M):
        trouble = "a corner of the body would touch a shelf or a wall while it turns there"
    if trouble:
        return ActionResult(REJECTED, f"the straight line to that point: {trouble}")
    return None


def _check_escape(f: Frame) -> ActionResult | None:
    if not f.rl_policy:
        return ActionResult(UNAVAILABLE, "no RL escape policy is installed")
    from . import escape  # numpy를 쓴다: 켰을 때만 읽는다
    why, _ = escape.check(f)
    return ActionResult(REJECTED, why) if why else None


def refusal(f: Frame, action: Action) -> str:
    """이미 고른 움직임을 이 모습에서 다시 검사한다(고르는 사이 둘레가 바뀌었을 수 있다). 되면 빈 글."""
    if action.tool == BACK_UP:
        bad = _check_back(f, float(action.args["distance_m"]))
    elif action.tool == MOVE_TO:
        bad = _check_move(f, float(action.args["x"]), float(action.args["y"]))
    elif action.tool == DRIVE:
        try:
            return drive.check(f, drive.parse(action.args["steps"]), inside_held)
        except ValueError as exc:
            return str(exc)
    elif action.tool == RL_ESCAPE:
        bad = _check_escape(f)
    elif action.tool == MAKE_WAY:
        bad = _check_make_way(f, action.args["other_robot"], action.args["to"], action.args.get("steps", ""), action.args.get("stuck_steps", ""))
    else:
        bad = None
    return bad.detail if bad is not None else ""


def _check_make_way(f: Frame, other: str, to: str, steps: str = "", stuck_steps: str = "") -> ActionResult | None:
    if to not in (*MAKE_WAY_TO, STEPS) if f.pair else to not in MAKE_WAY_TO:
        return ActionResult(REJECTED, "to must be parking, left, right or steps" if f.pair else "to must be parking, left or right")
    if to != STEPS and (steps or stuck_steps):
        return ActionResult(REJECTED, "steps and stuck_steps go only with to='steps'")
    if (bad := _may_ask(f, other)) is not None or to == PARKING:
        return bad
    if f.asides_left <= 0:
        return ActionResult(REJECTED, f"other robots moved over {ASIDES_MAX} times already, that is enough")
    if to == STEPS:
        legs = {}
        for name, text in ((other, steps), (f.robot, stuck_steps)):
            try:
                legs[name] = drive.parse(text) if text or name == other else ()
            except ValueError as exc:
                return ActionResult(REJECTED, f"steps for {name}: {exc}")
        why = pair.trouble(f, other, legs[other], legs[f.robot], inside_held)
        return ActionResult(REJECTED, why) if why else None
    why, _ = aside.plan(f.asides[other], to)
    return ActionResult(REJECTED, f"{other} cannot stand at its {to} side: {why}") if why else None


def _turn_short(f: Frame, args: dict) -> float:
    """두 로봇이 다 움직인 뒤 막힌 로봇이 돌 자리가 모자란 만큼(m). 나거나, 둘레를 몰라 셀 수 없거나, 막힌 로봇에게 준 단계가 없으면(다른 로봇이
    선 뒤에 다시 묻는다) 0."""
    if "stuck_steps" not in args:
        return 0.0
    room = pair.room_after(f, args["other_robot"], drive.parse(args["steps"]), drive.parse(args["stuck_steps"]), turn_room)
    return 0.0 if room is None else max(0.0, TURN_ROOM_M - room)


def _why_short(f: Frame, args: dict) -> str:
    """끝 자리에서 무엇이 돌 자리를 막는가(agent_facts를 켰을 때만)."""
    if not f.facts:
        return ""
    there = pair.stands_at(f, args["other_robot"], pair.end(f.asides[args["other_robot"]].pose, drive.parse(args["steps"])))
    ends = [drive.standing(there, q) for q in drive.stops(f.pose, drive.parse(args["stuck_steps"]))]
    return facts.lacks_room(min(ends, key=lambda e: turn_room(e.site, e.near)), BODY_REACH_M + TURN_ROOM_M)


def _tested(f: Frame, one: dict) -> str:
    """후보 하나를 진짜 도구와 같은 검사로 본 결과. 통과하면 다 움직인 뒤 막힌 로봇이 제자리에서 돌 때 남는 거리까지."""
    other, steps, mine = (str(one.get(n) or "") for n in ("other_robot", "steps", "stuck_steps"))
    try:
        legs = drive.parse(mine) if mine or not steps else ()  # 다른 로봇만 움직이는 답도 된다(_check_make_way와 같다)
        if not steps:
            why = drive.check(f, legs, inside_held)
        elif not f.pair:
            why = "only the stuck robot can be given steps"
        else:
            bad = _check_make_way(f, other, STEPS, steps, mine)
            why = bad.detail if bad else ""
    except ValueError as exc:
        why = str(exc)
    if why:
        return f"fails: {why}"
    around = pair.stands_at(f, other, pair.end(f.asides[other].pose, drive.parse(steps))) if steps else f
    way = _way_room(around, legs) + (_way_room(f.asides[other], drive.parse(steps), LITTLE_M) if steps else "")
    ends = [drive.standing(around, q) for q in (drive.stops(f.pose, legs) if legs else [f.pose])]
    rooms = [turn_room(e.site, e.near) for e in ends]
    if None in rooms:
        return f"passes{way}; the room to turn at the end is unknown"
    spare = min(rooms) - TURN_ROOM_M
    told = facts.lacks_room(ends[rooms.index(min(rooms))], BODY_REACH_M + TURN_ROOM_M)
    if spare >= 0.0:
        return f"passes{way}; at the end {math.floor(spare * 1000) / 10:.1f} cm to spare for a turn on the spot{told}"
    return f"passes the checks on the way, but at the end it is {math.ceil(-spare * 1000) / 10:.1f} cm short of room to turn on the spot{told}{way}"


def _way_room(f: Frame, legs, under: float = math.inf) -> str:
    """이 로봇이 가는 길에서 검사에 걸리기까지 남는 거리. under보다 넉넉하면 적지 않는다(비켜 주는 로봇은 좁을 때만 알린다)."""
    got = facts.tightest(drive.stages(f, legs)) if legs else None
    if got is None:
        return f"; on the way {f.robot} comes nearer to nothing that is more than 3 cm away" if legs and under == math.inf else ""
    if got[0] >= under:
        return ""
    return f"; on the way {f.robot} keeps {math.floor(max(got[0], 0.0) * 1000 + 1e-6) / 10:.1f} cm more than needed ({got[1]})"


def _may_ask(f: Frame, other: str) -> ActionResult | None:
    """막힌 로봇을 위해 other를 움직여도 되나."""
    o = next((o for o in f.others if o.name == other), None)
    if o is None:
        return ActionResult(REJECTED, f"{other} is not a robot on the floor")
    if math.dist(f.xy, (o.x, o.y)) > MAKE_WAY_REACH_M:
        return ActionResult(REJECTED, f"{other} is farther than {MAKE_WAY_REACH_M:g} m")
    if o.fault:
        return ActionResult(REJECTED, f"{other} cannot move ({o.fault})")
    if o.held_by_agent:
        return ActionResult(REJECTED, f"{other} is in its own recovery")
    if o.goal:
        return ActionResult(REJECTED, f"{other} is on its way ({o.goal}); wait instead")
    if o.phase in ("DOCKING", "AT_STATION", "CLEANING"):
        return ActionResult(REJECTED, f"{other} is working ({o.phase})")
    if other not in f.asides:  # 스스로 빠져나오는 중이거나, 소식이 늦거나, 사람이 붙잡아 둔 로봇
        return ActionResult(REJECTED, f"{other} takes no moves now")
    return None


def _way_made(f: Frame, args: dict) -> str:
    other, to = args["other_robot"], args["to"]
    if to == STEPS:
        x, y, _ = pair.end(f.asides[other].pose, drive.parse(args["steps"]))
        return (f"{other} drives '{args['steps']}' and ends at ({x:.2f}, {y:.2f})"
                + (f"; {f.robot} drives '{args['stuck_steps']}' once there is room" if "stuck_steps" in args else ""))
    if to == PARKING:
        return f"sends {other} to a parking place"
    _, got = aside.plan(f.asides[other], to)
    x, y, _ = got.spot
    return (f"{other} goes to ({x:.2f}, {y:.2f}) and stands along its {to} side; {got.beside_m:.2f} m of the aisle stays free "
            "beside it")
