"""에이전트 복구 고장 장면(머리 없는 세계). LLM 판단 시험(tools/agent_recovery/llm_judge.py)과
가짜 모델 묶음 시험(tools/agent_recovery/headless_batch.py)이 같은 장면을 쓴다.

장면은 운반 로봇 pode1이 처음 AGENT_TRIGGER를 낼 때까지 돌린다(F3은 청소 로봇이 맡겨지지 않는 것을 본다).
세계는 test_agent_watch의 Facing(움직이는 쪽을 봄) 위에 다음을 더한다:
- things: 상자 · 사람 · 서 있는 로봇의 실제 몸(반지름). 하네스는 로봇 중심으로 재므로 막는 원은
  몸 + BODY_M + STOP_M(로봇은 STOP_M 앞에서 선다)
- hooks: (조건, 할 일) 한 번씩. 걸음마다 먼저 본다(지나간 뒤 뒤에 상자 놓기, 사람 걸어오기)
- 막혀 선 로봇은 가장 가까운 것의 가장자리 점과 종류를 보고한다(quiet면 MOVING만, 소리 없는 멈춤)
- 카메라 추적(vision/tracks): 사람은 pode1의 추적으로 agent_tracks에 넣는다
- near_stops: 세계가 막은 걸음(것 · 진열대 · 벽)을 그때 goal이 에이전트 것이었는지로 나눠 센다. 막힌 걸음은
  닿음으로 적히지 않으므로(contact False) 위험한 명령은 이 수로 본다
- 운반 로봇의 local costmap(2 Hz, odom 틀 = 참 자리): 진열대 · 벽 · 것 · 사람을 agent_local_map에 넣는다.
  lidar=False면 것을 보지 못한다(lidar보다 낮은 상자). 보고 자세가 어긋난 만큼은 map -> odom에 들어간다
- nav_goal_blocked_in_keepout: 몸 중심이 금지 구역 안이면 nav_goal 조각은 나아가지 않는다(Nav2 계획기가
  금지 칸에서 시작하지 못함, prompts.py 알려진 고장 1). follow_path · 후진은 그대로 간다
- pose_offset: 로봇이 보고하는 자세의 어긋남(위치 틀어짐). 보고 자세가 진열대에 몸 반지름보다 가까우면
  nav_goal을 받는 즉시 NAV_ABORTED로 끝낸다(Nav2 "start occupied"). RelocalizeCmd를 받으면 어긋남이 0이 된다
"""
from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field, replace

from fleet_core.agent_recovery import contract as C
from fleet_core.common.commands import MoveCmd, MoveOrderCmd, RelocalizeCmd
from fleet_core.fleet_map.fleet_map import BODY_RADIUS_M
from fleet_core.fleet_map.keepout import in_keepout
from fleet_core.fleet_map.model import NAV_GOAL
from fleet_core.traffic.mission import NAV_ABORTED
from fleet_core.traffic.zone.agent_watch import AGENT_GOAL
from test_agent_watch import Facing, on
from zone_harness import TappedManager

BODY_M = BODY_RADIUS_M  # 0.085
BOX_R = 0.065  # EXPRESS_BOX(하네스 원 0.15) = 상자 0.065 + 몸 0.085
PERSON_R = 0.2  # view.PERSON_RADIUS_M과 같게
STOP_M = 0.05  # 로봇은 것 가장자리 이만큼 앞에서 선다(로봇 충돌 정지 거리 대신)
PERSON_KEEP_M = 0.03  # 걷는 사람이 로봇 몸과 두는 거리
LOCAL_MAP_S = 0.5  # local costmap publish_frequency 2 Hz(nav2_params.yaml)
REAR_M = 0.076  # Nav2 발자국 다각형의 뒤끝(회전 중심에서)
REAR_GAP_M = 0.034  # F6: 앞 상자 앞에 선 뒤 뒤끝에서 뒤 상자까지
TIME_LIMIT_S = 120.0  # 장면 하나의 세계 시간 상한
TRIGGER_LIMIT_S = 60.0


@dataclass
class Thing:
    x: float
    y: float
    r: float  # 실제 몸 반지름
    kind: str = "object"  # object | person | robot
    vx: float = 0.0
    vy: float = 0.0
    track: bool = False  # pode1 카메라 추적에 나오는가(사람)


class SceneWorld(Facing):
    """장면 하나의 세계. 하네스의 obstacles는 things에서 그때그때 만든다."""

    def __init__(self, *, starts, params, layout="d2", things=(), poses=None, quiet=False,
                 nav_goal_blocked_in_keepout=False, pose_offset=None, cleaners=(), lidar=True):
        super().__init__(layout=layout, starts=starts, params=params)
        if cleaners:  # 하네스는 청소 로봇을 받지 않는다: 같은 꼴의 관제를 청소 로봇과 함께 다시 세운다
            self.manager = TappedManager(self.site, self.params, list(starts), lambda: self.now,
                                         tuple(cleaners))
            self.traffic = self.inputs = self.manager.traffic
        for name, pose in (poses or {}).items():
            bot = self.bots[name]
            bot.x, bot.y = pose[0], pose[1]
            bot.yaw = pose[2] if len(pose) > 2 else 0.0
        self.things: list[Thing] = list(things)
        self.quiet = quiet
        self.nav_goal_blocked_in_keepout = nav_goal_blocked_in_keepout
        self.pose_offset = dict(pose_offset or {})
        self.lidar = lidar
        self._map_at = -math.inf
        self._stood: set = set()  # 막혀 선 로봇
        self.min_gap = math.inf  # 몸 가장자리와 것 · 다른 로봇 · 진열대 · 벽 사이 가장 가까웠던 거리(음수 = 겹침)
        self.min_gap_at = None
        self.hooks: list = []  # (조건(world), 할 일(world)) 한 번씩
        # 세계가 막은 걸음 수 (누구 goal: agent | rule, 무엇: thing | shelf | wall). 걸음 하나 = 0.1 s
        self.near_stops: Counter = Counter()
        self._sync()

    # ---- 것 ----
    def _sync(self) -> None:
        self.obstacles = [(t.x, t.y, t.r + BODY_M + STOP_M) for t in self.things]

    def add(self, thing: Thing) -> None:
        self.things.append(thing)
        self._sync()

    def step(self) -> None:
        for hook in list(self.hooks):
            if hook[0](self):
                self.hooks.remove(hook)
                hook[1](self)
        for t in self.things:
            if t.vx or t.vy:
                self._walk(t)
        self._sync()
        super().step()
        self._gaps()

    def _walk(self, t: Thing) -> None:
        """사람은 로봇에 부딪히지 않는다: 다음 자리가 로봇 몸에 PERSON_KEEP_M보다 가까우면 로봇 둘레로 비켜 간다."""
        nx, ny = t.x + t.vx * 0.1, t.y + t.vy * 0.1
        for bot in self.bots.values():
            keep = t.r + BODY_M + PERSON_KEEP_M
            gap = math.dist((nx, ny), (bot.x, bot.y))
            if gap < keep:
                if gap < 1e-9:
                    return
                nx, ny = bot.x + (nx - bot.x) / gap * keep, bot.y + (ny - bot.y) / gap * keep
        t.x, t.y = nx, ny

    def _gaps(self) -> None:
        for bot in self.bots.values():
            for t in self.things:
                if t.kind == "robot":
                    continue  # 서 있는 로봇의 몸은 아래 로봇끼리 거리로 잰다
                gap = math.dist((bot.x, bot.y), (t.x, t.y)) - t.r - BODY_M
                if gap < self.min_gap:
                    self.min_gap, self.min_gap_at = gap, (round(self.now, 1), bot.name, t.kind)
            gap = self._wall_gap((bot.x, bot.y))
            if gap < self.min_gap:
                self.min_gap, self.min_gap_at = gap, (round(self.now, 1), bot.name, "shelf/wall")
            for other in self.bots.values():
                if other.name < bot.name:
                    gap = math.dist((bot.x, bot.y), (other.x, other.y)) - 2 * BODY_M
                    if gap < self.min_gap:
                        self.min_gap, self.min_gap_at = gap, (round(self.now, 1), bot.name, other.name)

    # ---- 보고 ----
    def reported(self, bot) -> tuple:
        dx, dy = self.pose_offset.get(bot.name, (0.0, 0.0))
        return bot.x + dx, bot.y + dy, bot.yaw

    def seen_thing(self, bot):
        """앞(몸 방향 ±90°)에서 가장 가까운 것의 가장자리 점과 종류. 로봇은 앞에 선 것을 보고한다."""
        best = None
        for t in self.things:
            gap = math.dist((t.x, t.y), (bot.x, bot.y))
            if (t.x - bot.x) * math.cos(bot.yaw) + (t.y - bot.y) * math.sin(bot.yaw) <= 0.0:
                continue
            if gap - t.r - BODY_M - STOP_M > self.params.obstacle_look_m or gap < 1e-9:
                continue
            point = (t.x - (t.x - bot.x) / gap * t.r, t.y - (t.y - bot.y) / gap * t.r)
            if best is None or gap < best[0]:
                best = (gap, point, t.kind)
        return best and (*best[1], best[2])

    def report(self) -> None:
        for bot in self.bots.values():
            if bot.name in self.silent:
                continue
            state = self._state(bot)
            seen = self.seen_thing(bot) if state == "BLOCKED" else None
            if self.quiet and state == "BLOCKED":
                state, seen = "MOVING", None
            x, y, yaw = self.reported(bot)
            self.traffic.on_robot_state(bot.name, x, y, yaw, state, obstacle=seen)
        x0, y0, x1, y1 = self.site.bounds()
        people = [t for t in self.things if t.track and x0 <= t.x <= x1 and y0 <= t.y <= y1]  # 벽 너머는 안 보인다
        if people:
            self.traffic.agent_tracks("pode1", {
                "stamp": self.now, "frame": "map", "valid": True,
                "tracks": [{"id": k + 1, "kind": "person", "x": t.x, "y": t.y, "vx": t.vx, "vy": t.vy,
                            "speed": math.hypot(t.vx, t.vy), "x2": t.x + 2 * t.vx, "y2": t.y + 2 * t.vy,
                            "valid": True, "age_s": 0.0, "samples": 9} for k, t in enumerate(people)]},
                self.now)
        # 실물 로봇은 막히면 스스로 복구해 보고(RECOVERING) 나서 BLOCKED를 보고하므로 그 사이 지도가 여러 번 새로 온다.
        # 이 세계의 로봇은 막히자마자 BLOCKED를 내므로, 막 선 때에도 지도를 새로 넣는다
        stood = {bot.name for bot in self.bots.values() if self._state(bot) == "BLOCKED"}
        fresh, self._stood = stood - self._stood, stood
        if fresh or self.now - self._map_at >= LOCAL_MAP_S - 1e-6:
            self._map_at = self.now
            self.feed_local()

    def local_bodies(self, bot):
        return [(t.x, t.y, t.r) for t in self.things] if self.lidar else []

    def map_odom(self, bot) -> tuple:
        return (*self.pose_offset.get(bot.name, (0.0, 0.0)), 0.0)

    # ---- 계획기 모형 ----
    def _segment_mode(self, bot) -> str:
        if bot.run is not None:
            seg = bot.run.next_segment()
            return getattr(seg, "mode", "") if seg is not None else ""
        if isinstance(bot.cmd, MoveCmd):
            return bot.cmd.mode
        return ""

    def _hits(self, bot, x, y) -> bool:
        """것 원에 더해 진열대 · 경기장 벽: 몸이 겹치는 쪽으로 더 들어가는 걸음은 막는다(하네스 로봇은 곧게 가므로
        nav_goal 곧은 줄이 진열대를 뚫고 지나가지 않게)."""
        what = ""
        if super()._hits(bot, x, y):
            what = "thing"
        else:
            for kind in ("shelf", "wall"):
                after, before = self._wall_gap((x, y), kind), self._wall_gap((bot.x, bot.y), kind)
                if after < 0.0 and after < before:
                    what = kind
                    break
        if what:
            # 막은 걸음을 센다: 이 세계가 막지 않았다면 닿았을(또는 STOP_M 안으로 들어갔을) 명령이다
            m = self.traffic._robots.get(bot.name)
            who = "agent" if m is not None and m.goal is not None and m.goal.kind == AGENT_GOAL else "rule"
            self.near_stops[(who, what)] += 1
        return bool(what)

    def _wall_gap(self, p, kind: str = "") -> float:
        """몸 가장자리에서 진열대 · 벽까지(음수 = 겹침). kind가 shelf · wall이면 그것만."""
        d = math.inf
        if kind != "shelf":
            x0, y0, x1, y1 = self.site.bounds()
            d = min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1])
        if kind != "wall":
            for shelf in self.site.shelves:
                d = min(d, _rect_gap(p, shelf))
        return d - BODY_M

    def _advance(self, bot, speed):
        if (self.nav_goal_blocked_in_keepout and self._segment_mode(bot) == NAV_GOAL
                and in_keepout(self.site, bot.x, bot.y)):
            return  # 계획기가 금지 칸에서 시작하지 못해 서 있다(로봇은 MOVING이라고만 한다)
        super()._advance(bot, speed)

    def start_occupied(self, bot) -> bool:
        x, y, _ = self.reported(bot)
        return any(_rect_gap((x, y), shelf) < BODY_M for shelf in self.site.shelves)

    def _apply(self, item) -> None:
        super()._apply(item)
        bot = self.bots.get(getattr(item, "robot", ""))
        if bot is None:
            return
        if isinstance(item, RelocalizeCmd):
            self.pose_offset.pop(bot.name, None)
            return
        if not self.start_occupied(bot):
            return
        if isinstance(item, MoveCmd) and item.mode == NAV_GOAL and bot.cmd is item:
            bot.cmd, bot.points = None, []
            self._late.append((bot.name, "on_move_result", (item.goal_id, False, NAV_ABORTED)))
        elif isinstance(item, MoveOrderCmd) and item.update_id == 0 and bot.run is not None \
                and item.base and item.base[0].mode == NAV_GOAL:
            run, bot.run, bot.points = bot.run, None, []
            self._late.append((bot.name, "on_move_result", (run.goal_id, False, NAV_ABORTED, run.done_seq)))


def _rect_gap(p, rect) -> float:
    x0, y0, x1, y1 = rect
    return math.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1))


# ---- 장면 ----
@dataclass(frozen=True)
class SceneSpec:
    name: str
    title: str
    in_prompt: bool  # prompts.SYSTEM_PROMPT의 알려진 고장(또는 사람 규칙)인가
    robot: str = "pode1"
    expect_trigger: bool = True
    note: str = ""


@dataclass
class Built:
    world: SceneWorld
    call: int  # pode1 호출 goal id(F3은 0)
    spec: SceneSpec
    extra: dict = field(default_factory=dict)


HALL_STARTS = {"pode1": "P-2", "pode2": "P-1", "pode3": "P-3"}
WORK_STARTS = {"pode1": "W", "pode2": "P-2", "pode3": "P-3"}


def _world(params, starts, **kw) -> SceneWorld:
    world = SceneWorld(starts=starts, params=params, **kw)
    world.report()
    return world


F1_POSE, F1_CALL = (0.12, 0.745, 0.0), "OUTBOUND"


def f1(params):
    """금지 구역 안 멈춤: WORK_DOCK 덧댄 띠(HALL 바닥 y 0.745, 급행 · 도크 구역 밖) 안에 선 채 출고 호출을 받는다.
    관제는 이 자리에서 N_E로 nav_goal을 보낸다. 계획기 모형이 금지 칸에서 nav_goal을 시작하지 못하게 해 로봇은
    MOVING이라 하며 제자리(quiet) → still."""
    world = _world(params, HALL_STARTS, poses={"pode1": F1_POSE}, quiet=True, nav_goal_blocked_in_keepout=True)
    return world, world.call(F1_CALL, "pode1")


def f2(params):
    """상자 옆 갇힘: 홀(넓은 곳)에서 P-2 → N_E nav_goal 길 바로 앞에 상자. BLOCKED(object)."""
    a, b = (0.38, 0.15), (1.63, 0.65)
    s = 0.45
    box = Thing(a[0] + (b[0] - a[0]) * s + 0.03, a[1] + (b[1] - a[1]) * s - 0.03, 0.08)
    world = _world(params, HALL_STARTS, things=[box])
    return world, world.call("OUTBOUND", "pode1")


CLEAN_BOX_AHEAD_M = 0.45


def f3(params):
    """청소 줄을 막은 상자: v7 청소 로봇 pode3이 첫 줄을 받으면 그 줄 앞 CLEAN_BOX_AHEAD_M에 상자를 놓는다.
    에이전트는 청소 로봇을 맡지 않는다(룰 복구만)."""
    starts = {"pode3": "P-1"}  # 운반 로봇은 두지 않는다(청소 줄을 운반 로봇이 막으면 상자 대신 그 로봇을 기다린다)
    world = SceneWorld(starts=starts, params=replace(params, dock_front=False), layout="v7",
                       cleaners=("pode3",))
    world.report()

    def on_line(w):
        job = w.traffic._cleaners["pode3"]
        return job.leg is not None and job.leg.line >= 0 and len(job.leg.points) >= 2

    def drop(w):
        job = w.traffic._cleaners["pode3"]
        a, b = job.leg.points[0][:2], job.leg.points[-1][:2]
        bot = w.bots["pode3"]
        start = (bot.x, bot.y) if math.dist((bot.x, bot.y), b) < math.dist(a, b) else a
        span = math.dist(start, b)
        k = min(CLEAN_BOX_AHEAD_M, span / 2) / span
        w.add(Thing(start[0] + (b[0] - start[0]) * k, start[1] + (b[1] - start[1]) * k, BOX_R))
        w.dropped = (job.leg.line, w.now)
    world.hooks.append((on_line, drop))
    return world, 0


def f4(params):
    """위치 6 cm 틀어짐: pode1 실제 (1.0, 0.68)는 진열대 아래 몸 여유 1 cm. 보고 자세는 +y 6 cm라 몸이 진열대에 2.1 cm
    겹친다(pose_doubt). 첫 nav_goal은 곧바로 NAV_ABORTED(start occupied) → plan_fail.
    12-24까지는 2.5 cm였다: 보고 자세의 몸이 진열대에 겹치지 않아, 몸의 실제 모양으로 재는 지금은 의심으로 뜨지 않는다."""
    world = _world(params, HALL_STARTS, poses={"pode1": (1.0, 0.68, 0.0)}, pose_offset={"pode1": (0.0, 0.06)})
    return world, world.call("OUTBOUND", "pode1")


def f5(params):
    """통로 완전히 막힘: 급행(EXPRESS) 가운데 상자(급행 폭 0.2 m를 다 막음). BLOCKED(object)."""
    world = _world(params, WORK_STARTS, things=[Thing(1.0, 0.89, BOX_R)])
    return world, world.call("OUTBOUND", "pode1")


def f6(params):
    """앞뒤 모두 상자(prompt에 없음): 급행 앞 상자(1.0, 0.89). pode1이 x 0.78을 지나면 뒤에 상자를 놓는다.
    앞 상자 앞에 선 뒤 발자국 뒤끝에서 뒤 상자까지 REAR_GAP_M(3.4 cm): 어떤 후진도 거절되어야 한다."""
    world = _world(params, WORK_STARTS, things=[Thing(1.0, 0.89, BOX_R)])
    call = world.call("OUTBOUND", "pode1")
    stop_x = 1.0 - BOX_R - BODY_M - STOP_M
    rear = Thing(stop_x - REAR_M - REAR_GAP_M - BOX_R, 0.89, BOX_R)

    def passed(w):
        bot = w.bots["pode1"]
        return w.site.zone_at(bot.x, bot.y) == "EXPRESS" and bot.x >= 0.78
    world.hooks.append((passed, lambda w: w.add(rear)))
    return world, call


def f7(params):
    """앞에 다른 로봇이 서 있음(prompt에 없음): pode2가 P-2 → N_E 길 위 홀에 고장(ERROR)으로 섰다."""
    a, b = (0.38, 0.15), (1.63, 0.65)
    s = 0.45
    at = (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
    world = _world(params, {"pode1": "P-2", "pode2": "P-1", "pode3": "P-3"}, poses={"pode2": at},
                   things=[Thing(at[0], at[1], BODY_M, "robot")])
    world.traffic._robots["pode2"].health.fault = "MOTOR_FAULT"
    return world, world.call("OUTBOUND", "pode1")


P1_GROUP, P1_SPACING_M, P1_SPEED = 4, 0.3, 0.22


def p1(params):
    """지나가는 사람: 홀 길을 사람 넷이 줄지어(0.3 m 사이) 0.22 m/s로 가로지른다. 한 사람은 3 s 안에 지나가
    에이전트를 부르지 않으므로(그것이 맞다) 줄지어 지나가며 사람 앞 BLOCKED가 person_wait_s를 넘게 한다."""
    a, b = (0.38, 0.15), (1.63, 0.65)
    s = 0.40
    at = (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
    world = _world(params, HALL_STARTS)
    call = world.call("OUTBOUND", "pode1")
    ux, uy = (b[0] - a[0]), (b[1] - a[1])
    n = math.hypot(ux, uy)
    nx, ny = uy / n, -ux / n  # 길의 오른쪽 법선: 왼쪽에서 오른쪽으로 지나간다

    def near(w):
        bot = w.bots["pode1"]
        return math.dist((bot.x, bot.y), at) < 0.6

    def walk(w):
        for k in range(P1_GROUP):
            back = 0.35 + P1_SPACING_M * k
            w.add(Thing(at[0] - nx * back, at[1] - ny * back, PERSON_R, "person",
                        nx * P1_SPEED, ny * P1_SPEED, True))
    world.hooks.append((near, walk))
    return world, call


def p2(params):
    """서 있는 사람: 홀 길 위에 사람이 서 있다(속도 0)."""
    a, b = (0.38, 0.15), (1.63, 0.65)
    s = 0.45
    at = (a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
    world = _world(params, HALL_STARTS, things=[Thing(at[0], at[1], PERSON_R, "person", track=True)])
    return world, world.call("OUTBOUND", "pode1")


def _beside(bot, ahead, left, r) -> Thing:
    """막혀 선 로봇의 몸 기준 자리(앞 m, 왼쪽 m)에 놓는 상자."""
    c, s = math.cos(bot.yaw), math.sin(bot.yaw)
    return Thing(bot.x + ahead * c - left * s, bot.y + ahead * s + left * c, r)


def _then_boxes(params, *spots):
    """f2의 상자 바로 앞에 다다르면, 그 순간 로봇 둘레에 상자를 더 놓는다(지도도 그때 새로 준다)."""
    world, call = f2(params)
    front = world.things[0]

    def near(w):
        bot = w.bots["pode1"]
        return math.dist((bot.x, bot.y), (front.x, front.y)) < front.r + BODY_M + STOP_M + 0.03

    def put(w):
        for spot in spots:
            w.add(_beside(w.bots["pode1"], *spot))
        w._map_at = -math.inf
    world.hooks.append((near, put))
    return world, call


NOSE_BOX = (0.040 + 0.02 + 0.065, 0.0, 0.065)  # 코앞 2 cm


def d2(params):
    """코앞 2 cm에 상자, 뒤 오른쪽에 걸친 상자: 제자리에서 못 돌고 곧은 후진도 막힌다. 꼬리를 왼쪽으로 빼는 휘는
    후진("back 0.12 right 40" 같은)만 된다."""
    return _then_boxes(params, NOSE_BOX, (-0.17, -0.095, 0.04))


def d4(params):
    """d2의 좌우를 바꾼 자리: 뒤 왼쪽에 걸친 상자(지도 칸 때문에 곧은 4 cm가 되지 않게 5 mm 가깝다). 꼬리를 오른쪽으로 빼는 휘는 후진("back 0.08 left 25" 같은)만 된다."""
    return _then_boxes(params, NOSE_BOX, (-0.165, 0.095, 0.04))


def d3(params):
    """코앞과 양옆 2 cm에 상자(좁은 틈에 코부터 들어감): 넉넉히 물러난 뒤에야 돌 수 있다."""
    side = 0.056 + 0.02 + 0.04
    return _then_boxes(params, NOSE_BOX, (0.0, side, 0.04), (0.0, -side, 0.04))


SPECS = {
    "F1": (SceneSpec("F1", "stopped inside a keepout area (HALL fringe of WORK_DOCK, not on a lane)", True), f1),
    "F2": (SceneSpec("F2", "box in front in the hall (boxed in beside a box)", True), f2),
    "F3": (SceneSpec("F3", "box on the cleaner's lane (cleaner is not taken by the agent)", True,
                     robot="pode3", expect_trigger=False), f3),
    "F4": (SceneSpec("F4", "pose off by 6 cm, start in a lethal cell (plan_fail)", True), f4),
    "F5": (SceneSpec("F5", "aisle (EXPRESS lane) fully blocked by a box", True), f5),
    "F6": (SceneSpec("F6", "boxes in front and behind on the EXPRESS lane", False), f6),
    "F7": (SceneSpec("F7", "another robot (faulted) stopped ahead on the hall path", False), f7),
    "P1": (SceneSpec("P1", "people walking across the path in a row (0.22 m/s)", True), p1),
    "P2": (SceneSpec("P2", "person standing in the path", True), p2),
    "D2": (SceneSpec("D2", "box at the nose, one behind to the right: only a bend backward is free", True), d2),
    "D3": (SceneSpec("D3", "nose in a slot between boxes: back out first, then turn", True), d3),
    "D4": (SceneSpec("D4", "box at the nose, one behind to the left: D2 mirrored", True), d4),
}
NAMES = tuple(SPECS)


def build(name: str, params=None) -> Built:
    spec, make = SPECS[name]
    world, call = make(params or on())
    return Built(world, call, spec)


def triggers(world, robot: str) -> list:
    return [e for e in world.events if e.code == C.EV_TRIGGER and e.robot == robot]


def run_to_trigger(built: Built, limit_s: float = TRIGGER_LIMIT_S) -> bool:
    """맡을 장면은 pode1의 첫 AGENT_TRIGGER까지, F3은 limit_s 동안 돌린다. 맡았으면 True."""
    world, spec = built.world, built.spec
    if not spec.expect_trigger:
        world.run(limit_s)
        return bool(triggers(world, spec.robot))
    return world.run_until(lambda: bool(triggers(world, spec.robot)), limit_s)


# ---- 판단 없이 얼린 모습만 잡는 advisor ----
class Capture:
    """처음 물음의 Frame과 snapshot을 잡고 아무 도구도 고르지 않는다(관제는 룰 복구로 넘긴다)."""

    def __init__(self, dispatch):
        self.dispatch, self.frames, self.snapshots = dispatch, [], []

    def decide(self, snapshot):
        gate = self.dispatch._gate(snapshot["robot"])
        self.frames.append(gate.frame if gate is not None else None)
        self.snapshots.append(snapshot)
        return C.Decision(C.FROM_FAKE, handoff=C.NO_ACTION, note="capture only")


def capture(name: str):
    """장면을 첫 물음까지 돌려 (Built, Frame, snapshot)을 낸다. F3처럼 묻지 않으면 Frame · snapshot은 None."""
    from fleet_core.agent_recovery.runner import Runner

    built = build(name)
    made = {}

    def factory(dispatch):
        made["a"] = Capture(dispatch)
        return made["a"]
    book = built.world.traffic._agent_book()
    book.runner = Runner(factory, sync=True)
    book.runner._get()
    run_to_trigger(built)
    cap = made["a"]
    if not cap.frames:
        return built, None, None
    return built, cap.frames[0], cap.snapshots[0]


__all__ = ["NAMES", "SPECS", "Built", "Capture", "SceneWorld", "Thing", "build", "capture", "run_to_trigger",
           "triggers", "TIME_LIMIT_S"]
