# ---- 에이전트 복구(agent_recovery, 기본 끔): 막힌 로봇을 LLM 에이전트가 맡아 풀고, 풀렸는지 본다 ----
# 부르는 때: 로봇이 BLOCKED를 보고함(blocked, 바로), 3 s 넘게 제자리(still), 길 찾기 실패(plan_fail = NAV_ABORTED),
# 같은 실패 2번(repeat_fail). 사람 앞 BLOCKED는 person_wait_s(3 s) 동안만 기다린 뒤 부른다.
# 정상으로 서 있는 때(구역 대기, 도킹, 작업, 양보, 자세 찾기, 로봇 자가 복구 RECOVERING)는 부르지 않는다.
# 맡은(lease) 동안에는 룰 복구(멈춤 · 막힘 · 가까움 감시, 비켜 서기, 주차로 비키기)와 step이 그 로봇에 손대지 않는다.
# 둘레(여유 · 빈 점 · 후진과 곧은 이동 검사)는 로봇의 local costmap으로 본다(agent_local_map, local_map.py). 지도가
# 없거나 오래되면 "모름"이고 후진 · 이동은 거절한다. 물을 때는 서 있는 동안 받은 지도 몇 장에서 모두 되는 움직임만 보기로 내고
# 받는다(STEADY_MAPS). 고른 움직임은 보내기 직전에 새 지도로 한 번 더 검사한다.
# 후진은 길 없이 거리만 보내 로봇의 Nav2 BackUp이 뒤를 보며 가고, 곧은 이동은 target_id "AGENT"를 달아 로봇이
# 앞의 물체를 보면 서게 한다(로봇 쪽 agent_guard. 꺼진 로봇은 그 이동을 거절한다).
# 풀림 확인 동안에만, 보고 자세가 지도와 맞고(agent_place.py) 제자리에서 돌 자리가 있을 때만 원래 길을 다시 달린다.
# 에이전트가 못 하면(시간 초과 · 오류 · 호출 상한 · 도구 안 고름 · 횟수) 맡기를 풀고, 가로챈 실패가 있으면 룰 복구가 세는 자리(_count_failure)를 그대로 부른다.
# 끼어드는 자리는 원래 메서드 안에 있다: step(drive.py) · _watch_stall(watch.py) · _goal_failed(base.py) ·
# on_move_result · on_retreat_result(results.py). 믹스인끼리 같은 메서드를 정의하지 않는다(test_zone_mixins).
# 끄면 이 믹스인은 아무것도 하지 않는다(_agent_holds가 늘 False, 가로채기 없음).
from __future__ import annotations

import math
import os
import time
from collections import deque
from dataclasses import dataclass, field

from fleet_core.agent_recovery import aside, drive
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.decision_log import DecisionLog
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.memory import (
    FAILED,
    SOLVED,
    Memory,
    Record,
    action_of,
    method_of,
    situation_of,
)
from fleet_core.agent_recovery.runner import Runner
from fleet_core.agent_recovery.view import (
    ASIDES_MAX,
    MAKE_WAY_REACH_M,
    TURN_ROOM_M,
    Frame,
    FrozenGateway,
    Other,
    back_point,
    inside_held,
    move_mode,
    people_near,
    refusal,
    snapshot,
    turn_room,
)
from fleet_core.common.commands import RESULT_ESTOP, MoveCmd, RelocalizeCmd, RetreatCmd
from fleet_core.fleet_map.fleet_map import BODY_RADIUS_M
from fleet_core.fleet_map.keepout import in_keepout
from fleet_core.fleet_map.model import FOLLOW_PATH, NAV_GOAL, SHARED
from fleet_core.fleet_map.model import RETREAT as RETREAT_MODE
from fleet_core.traffic.mission import (
    AT_STATION,
    BLOCKED,
    CLEANING,
    DOCKING,
    LOCALIZING,
    MOVE,
    NAV_ABORTED,
    RETREAT,
    ROBOT_DOCKED,
    ROBOT_ESTOP,
    SELF_RECOVERING,
)

from .agent_place import ASK, GIVE_UP, GO, LET_GO, PLACING, PoseCheck
from .robots import Goal

AGENT_GOAL = "agent"  # 에이전트 행동 goal의 종류(관제의 다른 결과 처리가 손대지 않는다)
ASKING, ACTING, VERIFYING = "asking", "acting", "verifying"
TURN_RAD = 0.15  # 이만큼 돌면 제자리가 아니다
ANSWER_SLACK_S = 1.0  # 일꾼이 시한(agent_timeout_s)을 넘기면 이만큼 더 기다린 뒤 넘긴다
MOVE_SPEED_MPS = 0.08  # 행동 시한을 셀 때 쓰는 느린 속도
ACT_SLACK_S = 10.0
RELOCALIZE_S = 3.0  # 위치 다시 잡기 뒤 보고 자세가 바뀔 시간
MAKE_WAY_MOVED_M = 0.2
PASSED_M = 0.35  # 막힘이 끝난 로봇이 붙어 선 로봇에서 이만큼 떨어지고 멀어지는 중이면 지나간 것이다(도는 원 둘의 반지름 합은 0.17)
AWAY_M = 0.05  # 가장 가까웠던 때보다 이만큼 멀어지면 멀어지는 중이다
PASS_HOLD_S = 30.0  # 지나가기를 이만큼까지만 기다린다: 서로 기다리다 굳지 않게
GO_ON_S = 1.0  # 한 단계가 끝난 뒤 자세가 새로 올 때까지
GO_ON_WAIT_S = 3.0  # 한 단계가 끝난 뒤에 만든 local costmap을 기다리는 상한
STOP_GAP_M = 0.01  # 가는 동안 새 지도에서 남은 길이 물체에 이보다 가까워지면 세운다
FROZEN_MOVE_M = 0.05  # 판단하는 사이 이만큼(또는 TURN_RAD) 움직였으면 고른 행동을 버리고 다시 묻는다
# 물을 때 보는 지도 수(초당 2장이라 3초). 12-24 두 대 장면 LLM 8판의 지도 424장으로 재니, 물을 때 통과한 움직임이 2 ~ 7초 뒤 떠나기 직전에
# 거절된 비율이 1장 9.8 %, 3장 3.4 %, 6장 0.7 %였다
STEADY_MAPS = 6
STEADY_S = 3.5  # 이보다 오래된 지도는 함께 보지 않고, 움직인 뒤 다시 물을 때 지도가 모이기를 이만큼까지 기다린다
STOOD_M, STOOD_RAD = 0.01, 0.05  # 지도를 받은 뒤 이만큼 움직였으면 다른 자리에서 본 지도다
OTHER_STOOD_M, OTHER_STOOD_RAD, OTHER_NEAR_M = 0.02, 0.1, 1.2  # 다른 로봇은 이 거리 안에 있을 때만, 이만큼 움직이거나 돌았으면 달라진 둘레다
PERSON = "person"
PERSON_RADIUS_M = 0.2  # 도구 검사에서 사람이 차지하는 둘레


@dataclass
class Episode:
    robot: str
    trigger: str
    failure: str
    started: float
    at: tuple  # 막힌 자세
    done_at: int  # 맡을 때 route.done
    still_s: float = 0.0
    resume: object = None  # 넘길 때 부르는 룰 복구(가로챈 _goal_failed)
    phase: str = ASKING
    tries: int = 0
    tried: list = field(default_factory=list)
    situation: str = ""
    job: object = None
    gate: object = None
    sent: dict | None = None  # 이번 물음에 보낸 상태(기록용)
    gather: float | None = None  # 묻기 전에 선 자리의 지도가 모이기를 기다리는 끝 시각
    look: tuple | None = None  # 물을 상태를 뒤에서 계산하는 중: (얼린 Frame, 그 일감)
    looked_at: float = 0.0  # 그 계산을 시작한 시각
    asked_at: float = 0.0
    action: C.Action | None = None
    source: str = ""
    method: str = ""
    goal_id: int = 0
    until: float = 0.0
    legs: tuple = ()  # 아직 안 보낸 단계(drive)
    road: tuple = ()  # 지금 가는 단계에서 몸이 지날 지도 자세(drive). 제자리에서 도는 동안도 든다
    beside: dict = field(default_factory=dict)  # 그 단계를 시작한 때 진열대 · 벽마다 몸까지의 거리(agent_touch)
    leg_done: float | None = None  # 앞 단계가 끝난 시각(이어서 갈 단계가 있을 때만)
    other: str = ""
    other_at: tuple | None = None
    aside: bool = False  # 지금 행동이 other를 통로 한쪽에 붙어 서게 하는 것이다
    again: bool = False  # other는 시키기 전에도 붙어 서 있었다: 이번에 실패해도 놓지 않는다
    held: tuple = ()  # 그렇게 세운(세우는) 로봇 이름들: 막힘이 끝나고 막힌 로봇이 지나갈 때까지 붙잡아 둔다
    asides: int = 0  # 그렇게 한 횟수
    side: object = None  # 다른 로봇도 직접 짠 단계를 달리는 중이면 그 몫(agent_pair.Ride)
    goal_edges: int | None = None  # 맡을 때 취소한 원래 goal이 덮은 다리 끝(돌아가기가 막힌 다리를 찾는 범위)
    verify_at: tuple | None = None
    calls: int = 0
    check: PoseCheck | None = None  # 위치를 보는 중(PLACING)
    lost: bool = False  # 마지막으로 본 때 보고 자세가 지도와 안 맞았다
    moved: bool = False  # 에이전트가 움직였고(위치 다시 잡기 포함) 그 뒤로 보고 자세가 맞는지 아직 못 봤다
    fixes: int = 0  # 자세를 고쳐 보낸 횟수


@dataclass
class AgentBook:
    eps: dict = field(default_factory=dict)
    still: dict = field(default_factory=dict)  # 이름 -> (자세, 그때부터)
    rest: dict = field(default_factory=dict)  # 이름 -> 이 시각까지 다시 맡지 않음
    fails: dict = field(default_factory=dict)  # 이름 -> 마지막 실패 사유
    runner: Runner | None = None
    finder: object = None  # 자세를 찾는 일꾼 스레드(agent_place)
    memory: Memory | None = None
    log: DecisionLog = field(default_factory=DecisionLog)
    run_id: str = ""
    tracks: dict = field(default_factory=dict)  # 로봇 -> (받은 시각, vision/tracks 사전)
    local: dict = field(default_factory=dict)  # 로봇 -> LocalMap(마지막 local costmap과 그때의 map -> odom)
    maps: dict = field(default_factory=dict)  # 로봇 -> 마지막 지도 몇 장: (LocalMap, 그때 자기 odom 자세, 그때 다른 로봇들의 자세)
    person_since: dict = field(default_factory=dict)  # 로봇 -> 사람 앞 BLOCKED가 시작된 시각
    passing: dict = field(default_factory=dict)  # 붙어 선 로봇 -> [막힘이 끝나 지나갈 로봇, 가장 가까웠던 거리, 이 시각까지]


class AgentWatch:
    # ---- 켬 · 맡음 ----
    def _agent_on(self) -> bool:
        return bool(getattr(self.params, "agent_recovery", False))

    def _agent_book(self) -> AgentBook:
        book = self.__dict__.get("_agent_bk")
        if book is None:
            book = self.__dict__["_agent_bk"] = AgentBook()
            p = self.params
            book.run_id = p.agent_run_id or time.strftime("%Y%m%d-%H%M%S")
            book.memory = Memory(p.agent_memory_path or None)
            book.log = DecisionLog(p.agent_log_path)
        return book

    def _agent_runner(self) -> Runner:
        book = self._agent_book()
        if book.runner is None:
            book.runner = Runner(self._agent_factory(), sync=self.params.agent_sync)
        return book.runner

    def _agent_factory(self):
        p = self.params

        def make(dispatch):
            from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig
            config = AdvisorConfig(model_id=p.agent_model, effort=p.agent_effort,
                                   timeout_s=p.agent_timeout_s, more_s=p.agent_more_s, call_cap=p.agent_call_cap,
                                   fake=True if p.agent_fake else None, pair=p.agent_pair)
            return Advisor(config, dispatch, p.agent_env_dir or os.getcwd())
        return make

    def _agent_holds(self, m) -> bool:
        if not self._agent_on():
            return False
        return m.name in self._agent_book().eps or self._agent_stands_aside(m)

    def _agent_quiet(self, m) -> bool:
        """맡았고, 원래 길을 달리는 확인 단계가 아니다: 관제의 주행과 룰 복구가 손대지 않는다."""
        if not self._agent_on():
            return False
        ep = self._agent_book().eps.get(m.name)
        return (ep is not None and ep.phase != VERIFYING) or self._agent_stands_aside(m) or bool(self._agent_ahead(m))

    def _agent_ahead(self, m) -> str:
        """m이 뒤따르는(급행 끝자리를 받기로 한, outbound_express) 앞 로봇을 에이전트가 움직이는 중이면 그 이름, 아니면 빈 글.
        앞 로봇이 물러날 수 있으므로 뒤 로봇은 그동안 선다. 원래 길로 다시 나아가면(확인 단계) 이어서 간다."""
        claims = self.grants.claimed_by(m.name)
        if not claims or m.route is None:
            return ""
        left = {edge.b for edge in m.route.edges[m.route.done:]}
        for h in (self._robots.get(self.grants.node_holder(node)) for node in claims if node in left):
            if h is None or h is m:
                continue
            ep = self._agent_book().eps.get(h.name)
            if self._agent_stands_aside(h) or (ep is not None and (ep.phase != VERIFYING or h.avoid.retreat_to)):
                return h.name
        return ""

    def _agent_stop_behind(self) -> None:
        for m in self._robots.values():
            if m.goal is None or m.goal.kind != MOVE or m.result_lost_at is not None:
                continue
            ahead = self._agent_ahead(m)
            if ahead:
                self._cancel_goal(m)
                self._event("INFO", "AGENT_STOP_BEHIND", f"stops behind {ahead}: the agent moves it", m.name)

    def _agent_stands_aside(self, m) -> bool:
        """다른 로봇의 막힘을 푸느라 통로 한쪽에 붙어 서는(선) 로봇인가. 그 로봇이 지나갈 때까지 관제의 다른 주행이 손대지 않는다."""
        book = self._agent_book()
        return m.name in book.passing or any(m.name in ep.held for ep in book.eps.values())

    def _agent_lent(self, o, m) -> bool:
        """o가 m이 아닌 다른 로봇의 막힘 때문에 붙어 서 있는가. 그동안 m의 막힘에서는 움직이지 않는다."""
        book = self._agent_book()
        return (o.name in book.passing and book.passing[o.name][0] != m.name) or any(
            o.name in ep.held for name, ep in book.eps.items() if name != m.name)

    def _agent_pass(self, m, ep: Episode, now: float) -> None:
        """m의 막힘이 끝났다. 붙어 선 로봇은 m이 옆을 지나갈 때까지 그대로 둔다."""
        for name in ep.held:
            self._agent_book().passing[name] = [m.name, math.inf, now + PASS_HOLD_S]
        ep.held = ()
        self._agent_let_pass(now)

    def _agent_let_pass(self, now: float) -> None:
        """지나갔거나, 더 갈 일이 없거나, 갈 수 없거나, 너무 오래 걸리면 붙어 선 로봇을 놓는다."""
        passing = self._agent_book().passing
        for name, (going, nearest, until) in list(passing.items()):
            o, m = self._robots.get(name), self._robots.get(going)
            gone = (o is None or m is None or now >= until or not m.available or m.health.fault or m.health.comm
                    or (m.goal is None and m.dest is None and m.route is None))
            if not gone:
                gap = math.dist((o.x, o.y), (m.x, m.y))
                passing[name][1] = nearest = min(nearest, gap)
                gone = gap >= max(PASSED_M, nearest + AWAY_M)
            if gone:
                del passing[name]

    # ---- 로봇 카메라 추적(vision/tracks): 관제 노드가 넣는다. 끄면 받지 않는다 ----
    def agent_tracks(self, robot: str, data: dict, now: float | None = None) -> None:
        if not self._agent_on() or not isinstance(data, dict):
            return
        self._agent_book().tracks[robot] = (self._clock() if now is None else now, data)

    # ---- 로봇의 local costmap(치명 칸, odom 틀)과 그때의 map -> odom: 관제 노드가 넣는다. 끄면 받지 않는다 ----
    def agent_local_map(self, robot: str, lmap, tf) -> None:
        if not self._agent_on() or robot in self._cleaners:
            return
        from fleet_core.agent_recovery.local_map import LocalMap  # numpy를 쓴다: 켰을 때만 읽는다
        book = self._agent_book()
        local = book.local[robot] = LocalMap(lmap, tuple(tf))
        if (m := self._robots.get(robot)) is not None:
            book.maps.setdefault(robot, deque(maxlen=STEADY_MAPS)).append((local, drive.body_frame(local.tf, (m.x, m.y, m.yaw)), self._agent_others(m)))

    def _agent_near(self, m, now: float, steady: bool = False):
        """막힌 로봇의 둘레(local costmap). 없거나 agent_map_age_s보다 오래됐으면 None = 모름. steady면 서 있는 동안 받은 여러 장으로 본다."""
        local = self._agent_book().local.get(m.name)
        if local is None or now - local.lmap.at > self.params.agent_map_age_s:
            return None
        from fleet_core.agent_recovery.local_map import LocalMap, NearView, SteadyView
        pose = (m.x, m.y, m.yaw)
        newest = NearView(local, pose, self.site)
        # 칸은 odom 틀이라 그대로 쓰고, 그 틀이 지도 어디에 놓이는지는 지금 것으로 본다(그사이 AMCL이 옮겼을 수 있다)
        older = [NearView(LocalMap(a.lmap, local.tf), pose, self.site) for a in self._agent_standing_maps(m, now)[1:]] if steady else []
        return SteadyView([newest, *older]) if older else newest

    def _agent_standing_maps(self, m, now: float) -> list:
        """m과 곁의 로봇이 지금 자리에 서 있는 동안 받은 지도들(새 것부터)."""
        book, out, others = self._agent_book(), [], self._agent_others(m)
        for local, at, seen in reversed(book.maps.get(m.name, ())):
            here = drive.body_frame(book.local[m.name].tf, (m.x, m.y, m.yaw))
            if (now - local.lmap.at > STEADY_S or _moved(at, here, STOOD_M, STOOD_RAD)
                    or any(_came_or_went(seen.get(n), others.get(n), (m.x, m.y)) for n in seen.keys() | others.keys())):
                break
            out.append(local)
        return out

    def _agent_others(self, m) -> dict:
        return {o.name: (o.x, o.y, o.yaw) for o in self._robots.values() if o is not m and o.placed}

    # ---- 틱마다 ----
    def _agent_tick(self, now: float) -> None:
        if not self._agent_on():
            return
        book = self._agent_book()
        self._agent_let_pass(now)
        for m in self._robots.values():
            ep = book.eps.get(m.name)
            if ep is None:
                self._agent_watch_still(m, now)
                continue
            if not m.available or m.health.fault or m.health.comm or not m.placed:
                self._agent_drop(m, ep, now, "robot is not available")
            elif ep.phase == PLACING:  # 움직임을 보내지 않으므로 PAUSE 동안에도 마친다. 끝나면 거기서 놓는다
                self._agent_placing(m, ep, now)
            elif (m.goal is None and self._agent_barred(m)) or self._agent_estopped(m) or self._agent_helper_estopped(ep):
                if ep.moved and ep.phase == ACTING and ep.action.tool == C.RELOCALIZE and now < ep.until:
                    continue  # 자세가 곧 바뀐다. 바뀐 뒤에 본다
                self._agent_let_go(m, ep, now, "the fleet sends no goals now")
            elif ep.phase == ASKING:
                self._agent_poll(m, ep, now)
            elif ep.phase == ACTING:
                self._agent_acting(m, ep, now)
            else:
                self._agent_verifying(m, ep, now)
        self._agent_stop_behind()

    def _agent_barred(self, m) -> bool:
        """관제가 이 로봇에 새 goal을 내지 않는 동안(STOP · PAUSE · 모드 대기 · 수동 보류 · 비상정지, drive.step과 같다). 가던 goal은
        관제의 다른 goal처럼 STOP과 비상정지만 거둔다."""
        return not self.running or self._held(m) or self._estop_waits(m)

    @staticmethod
    def _agent_estopped(m) -> bool:
        """로봇이 비상정지라고 보고했는가. 걸려 있던 goal의 결과가 늦거나 안 와도 기다리지 않고 놓는다(함께 가던 로봇도 선다)."""
        return m.report.robot_state == ROBOT_ESTOP or m.estop_stopped

    def _agent_helper_estopped(self, ep: Episode) -> bool:
        """비켜 주러 가는 다른 로봇이 비상정지로 섰는가. 막힌 로봇도 세우고 놓는다."""
        if ep.phase != ACTING or not (ep.aside or ep.side is not None):
            return False
        other = self._robots.get(ep.other)
        return other is not None and self._estop_waits(other)

    def _agent_let_go(self, m, ep: Episode, now: float, why: str) -> None:
        """맡기를 놓는다. 에이전트가 움직이다 멈췄으면 자세가 맞는지 보고 놓는다."""
        for r in (m, self._robots.get(ep.other)):
            if r is not None and self._agent_estopped(r):  # 비상정지로 선 로봇에 바로 다시 보내지 않게(_estop_forget과 같다)
                r.retry_at = max(r.retry_at, now + self.params.move_retry_wait_s)
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)
        if ep.moved:
            self._agent_stop_aside(ep)  # 그동안은 아무도 지켜보지 않으므로 가던 다른 로봇을 먼저 세운다
            self._agent_place(m, ep, now, LET_GO, why)
        else:
            self._agent_drop(m, ep, now, why)

    # ---- 부르는 때 ----
    def _agent_may_start(self, m, now: float) -> bool:
        book = self._agent_book()
        if now - m.report.last_seen > self.params.comm_timeout_s:
            return False  # 소식이 끊겨 지금 자리를 모른다(health.comm은 틱에서만 바뀐다)
        return (m.available and m.placed and not m.health.fault and not m.health.comm
                and m.result_lost_at is None and self.running and m.name not in self._cleaners
                and m.name not in book.eps and not self._agent_stands_aside(m) and now >= book.rest.get(m.name, -math.inf)
                and not self._localizing(m) and not self._estop_waits(m))

    def _agent_normal(self, m, now: float) -> bool:
        """정상으로 서 있는가(부르지 않는다)."""
        book = self._agent_book()
        person_block = m.report.robot_state == BLOCKED and self._agent_person_ahead(m, now)
        if not person_block:
            book.person_since.pop(m.name, None)  # 사람 앞 대기는 끊기면 처음부터 다시 잰다
        goal = m.goal
        if goal is None or goal.kind not in (MOVE, RETREAT):
            return True
        if m.phase in (DOCKING, AT_STATION, CLEANING):
            return True
        if self._held(m) or m.hold or m.arrival_by is not None or now < m.settle_until:
            return True
        if now < m.avoid.yield_until or m.avoid.robot_yield_at is not None:
            return True
        if m.move_order is not None and getattr(m.move_order, "waiting", False):
            return True
        if m.name in self.grants.waiting():
            return True
        rep = m.report
        if rep.local_yield or rep.robot_state in (SELF_RECOVERING, DOCKING, LOCALIZING, ROBOT_DOCKED):
            return True
        if person_block:
            since = book.person_since.setdefault(m.name, now)
            return now - since < self.params.person_wait_s  # 사람 앞에서 기다리는 시간만 정상
        return False

    def _agent_person_ahead(self, m, now: float) -> bool:
        """막은 것이 사람인가. 로봇이 종류를 모르면(unknown) 카메라 추적에 지금 길 안의 사람이 있는지 본다."""
        kind = _blocker_kind(m)
        if kind == PERSON:
            return True
        if kind not in ("", "unknown"):
            return False
        people = people_near((m.x, m.y, m.yaw), self._agent_book().tracks, now)
        return any(q["valid"] and q["kind"] == PERSON and q["in_way_now"] for q in people)

    def _agent_still_for(self, m, now: float) -> float:
        """제자리에 선 시간. 정상으로 서 있거나 부를 수 없으면 0."""
        book = self._agent_book()
        if self._agent_normal(m, now):
            book.still.pop(m.name, None)
            return 0.0
        pose = (m.x, m.y, m.yaw)
        rec = book.still.get(m.name)
        if rec is None or _moved(rec[0], pose, self.params.agent_still_m):
            book.still[m.name] = (pose, now)
            return 0.0
        return now - rec[1]

    def _agent_watch_still(self, m, now: float) -> None:
        if not self._agent_may_start(m, now):
            self._agent_book().still.pop(m.name, None)
            self._agent_book().person_since.pop(m.name, None)  # 맡을 수 없던 동안은 사람 앞 대기도 잇지 않는다
            return
        if m.report.robot_state == BLOCKED and not self._agent_normal(m, now):
            self._agent_start(m, C.BLOCKED_NOW, "", now, None)  # BLOCKED 보고는 기다리지 않는다
            return
        still = self._agent_still_for(m, now)
        if still >= self.params.agent_still_s - 1e-9:
            self._agent_start(m, C.STILL, "", now, None, still)

    def _agent_take_failure(self, m, reason: str) -> bool:
        """룰 복구가 이동 실패 · 멈춤을 세려는 자리(_goal_failed의 agent_may_take). 에이전트가 맡으면 True."""
        if not self._agent_on():
            return False
        now, book = self._clock(), self._agent_book()
        ep = book.eps.get(m.name)

        def resume():
            self._count_failure(m, reason)
        if ep is not None:
            if ep.phase == VERIFYING:
                if ep.resume is None:
                    ep.failure, ep.resume = reason, resume  # 넘기면 룰이 이 실패를 센다
                else:
                    first = ep.resume

                    def both():
                        first()
                        if not m.health.fault:  # 앞 실패로 이미 격리됐으면 더 세지 않는다
                            resume()
                    ep.resume = both  # 가로챈 실패와 확인 중 실패를 룰이 모두 센다
                self._agent_failed_try(m, ep, now, f"{reason} while checking")
            elif ep.phase in (ASKING, PLACING) and ep.resume is None:
                ep.failure, ep.resume = reason, resume  # 묻는 사이 원래 goal이 끝났다: 넘기면 룰이 센다
            return True
        if not self._agent_may_start(m, now):
            return False
        before = book.fails.get(m.name) if m.attempts > 0 else None
        book.fails[m.name] = reason
        if reason == NAV_ABORTED:
            trigger = C.PLAN_FAIL
        elif before == reason:
            trigger = C.REPEAT_FAIL
        else:
            return False
        self._agent_start(m, trigger, reason, now, resume)
        return True

    # ---- 맡기 · 묻기 ----
    def _agent_start(self, m, trigger, failure, now, resume, still_s=0.0) -> None:
        book = self._agent_book()
        route = m.route
        ep = Episode(m.name, trigger, failure, now, (m.x, m.y, m.yaw),
                     route.done if route is not None else 0, still_s, resume)
        ep.held = tuple(name for name, (going, *_) in book.passing.items() if going == m.name)  # 지나가다 다시 막혔다
        for name in ep.held:
            del book.passing[name]
        book.eps[m.name] = ep
        book.still.pop(m.name, None)
        if m.goal is not None and m.goal.kind != AGENT_GOAL:
            ep.goal_edges = m.goal.edges
            self._cancel_goal(m)  # 판단하는 동안 원래 goal이 로봇을 움직이지 않게(얼린 상태와 실제가 같게)
        why = (f"{failure} " if failure else f"still {still_s:.1f} s " if still_s
               else f"reports BLOCKED ({_blocker_kind(m) or 'unknown'}) " if trigger == C.BLOCKED_NOW else "")
        self._event("WARN", C.EV_TRIGGER, f"{trigger}: {why}at ({m.x:.3f}, {m.y:.3f})", m.name)
        self._agent_place(m, ep, now, ASK, since=now - self.params.agent_map_age_s, wait_s=0.0)

    def _agent_frame(self, m, ep: Episode, now: float, asides: bool = False, steady: bool = False) -> Frame:
        """asides면 m을 위해 붙어 설 수 있는 로봇들의 둘레도 담는다(물을 때와 고른 것을 다시 볼 때만). steady면 둘레를 여러 장으로 본다(물을 때만)."""
        p, book = self.params, self._agent_book()
        others = tuple(self._agent_other(o, m) for o in self._robots.values()
                       if o is not m and o.placed)
        people = people_near((m.x, m.y, m.yaw), book.tracks, now)
        discs = [(o.x, o.y, o.body_m) for o in others]
        discs += [(q["x"], q["y"], PERSON_RADIUS_M) for q in people if q["valid"] and q["kind"] == PERSON]
        scene = Scene(self.site, BODY_RADIUS_M, discs)
        route = m.route
        goal = None
        if route is not None and route.done < len(route.edges):
            node = route.edges[route.done].b
            goal = {"node": node, "x": self.site.nodes[node].x, "y": self.site.nodes[node].y,
                    "dest": m.dest or "",
                    "drive": "planned" if route.edges[route.done].mode == NAV_GOAL else "straight"}
        rep = m.report
        blocker = None
        if rep.obstacle is not None:
            blocker = {"x": rep.obstacle[0], "y": rep.obstacle[1],
                       "kind": rep.obstacle[2] if len(rep.obstacle) > 2 else "unknown"}
        return Frame(m.name, "cleaner" if m.name in self._cleaners else "transport",
                     (m.x, m.y, m.yaw), self.site.zone_at(m.x, m.y) or "",
                     tuple(self.grants.held_by(m.name)), self.site, scene, others, ep.trigger,
                     ep.still_s, ep.failure, 2 if ep.trigger == C.REPEAT_FAIL else int(bool(ep.failure)),
                     goal, blocker, self._agent_carrying(m), tuple(_public(t) for t in ep.tried),
                     None, p.agent_relocalize, people, self._agent_near(m, now, steady),
                     ep.lost, self._agent_asides(m, now, steady) if asides else {}, max(0, ASIDES_MAX - ep.asides), p.agent_pair)

    def _agent_asides(self, m, now: float, steady: bool = False) -> dict:
        """m을 위해 비켜 설 수 있는 로봇마다 그 로봇의 둘레. 할 일이 있거나 움직이면 안 되는 로봇은 없다."""
        return {o.name: self._agent_frame_of(o, m, now, steady) for o in self._robots.values()
                if o is not m and o.goal is None and o.name not in self._cleaners and math.dist((m.x, m.y), (o.x, o.y)) <= MAKE_WAY_REACH_M
                and self._agent_can_move(o) and not self._agent_lent(o, m)}

    def _agent_frame_of(self, o, m, now: float, steady: bool = False) -> Frame:
        """m을 위해 비켜 설 로봇 o의 둘레."""
        others = tuple(self._agent_other(q, m) for q in self._robots.values() if q is not o and q.placed)
        people = people_near((o.x, o.y, o.yaw), self._agent_book().tracks, now)
        discs = [(q.x, q.y, q.body_m) for q in others]
        discs += [(q["x"], q["y"], PERSON_RADIUS_M) for q in people if q["valid"] and q["kind"] == PERSON]
        fit = self._agent_fit(o, now - self.params.agent_map_age_s) if self.params.agent_pose_fit > 0.0 else None
        return Frame(o.name, "transport", (o.x, o.y, o.yaw), self.site.zone_at(o.x, o.y) or "",
                     tuple(self.grants.held_by(o.name)), self.site, Scene(self.site, BODY_RADIUS_M, discs), others, "",
                     people=people, near=self._agent_near(o, now, steady),
                     lost=fit is not None and fit < self.params.agent_pose_fit)

    def _agent_can_move(self, o) -> bool:
        """막히지 않은 로봇에 에이전트가 움직임을 보내도 되는가."""
        return (o.available and o.placed and not o.health.fault and not o.health.comm and not self._agent_barred(o)
                and self._clock() - o.report.last_seen <= self.params.comm_timeout_s  # health.comm은 틱에서만 바뀐다
                and not self._localizing(o) and o.name not in self._agent_book().eps
                and o.report.robot_state not in (SELF_RECOVERING, DOCKING, LOCALIZING))

    def _agent_other(self, o, m) -> Other:
        """m의 막힘에서 본 다른 로봇 o."""
        plan = getattr(o.plan, "points", ()) or ()
        return Other(o.name, o.x, o.y, o.report.robot_state, o.phase,
                     o.goal.kind if o.goal is not None else "", o.health.fault or o.health.comm,
                     o.name in self._agent_book().eps or self._agent_lent(o, m),
                     tuple((round(x, 2), round(y, 2)) for x, y, *_ in plan[:6]),
                     BODY_RADIUS_M, o.yaw)

    def _agent_carrying(self, m) -> tuple:
        view = getattr(m, "dispatch", None)
        return (str(view.station),) if view is not None and getattr(view, "station", "") else ()

    def _agent_ask(self, m, ep: Episode, now: float) -> None:
        if self._agent_barred(m):  # 실패한 뒤 다시 묻는 길: 기억에서 꺼낸 행동은 틱을 기다리지 않고 나간다
            self._agent_drop(m, ep, now, "the fleet sends no goals now")
            return
        if self._agent_gathers(m, ep, now):
            return
        frame = self._agent_frame(m, ep, now, asides=True, steady=True)
        ep.phase, ep.job, ep.looked_at = ASKING, None, now
        ep.look = frame, self._agent_runner().look(lambda: snapshot(frame))
        self._agent_looking(m, ep, now)

    def _agent_looking(self, m, ep: Episode, now: float) -> None:
        """뒤에서 계산하던 상태가 나왔으면 묻는다. 시한은 모델의 답과 같은 길이로 따로 센다."""
        frame, look = ep.look
        if not look.done():
            if now - ep.looked_at > self.params.agent_timeout_s:
                look.cancel()
                ep.look = None
                self._agent_handoff(m, ep, now, C.TIMEOUT, "the state was not worked out in time")
            return
        ep.look = None
        if (exc := look.exception()) is not None:
            self._agent_handoff(m, ep, now, C.ERROR, f"no state to ask with: {type(exc).__name__}: {exc}")
            return
        self._agent_ask_with(m, ep, frame, look.result(), now)

    def _agent_ask_with(self, m, ep: Episode, frame: Frame, snap: dict, now: float) -> None:
        book = self._agent_book()
        if not ep.situation:
            ep.situation = situation_of(snap, frame.zone).key()
        gate = FrozenGateway(frame)
        ep.gate, ep.phase, ep.asked_at, ep.job, ep.sent = gate, ASKING, now, None, snap
        memory_failed = any(t.get("source") == C.FROM_MEMORY and t.get("solved") is False for t in ep.tried)
        known = None if memory_failed else book.memory.trusted(ep.situation, skip=[t["method"] for t in ep.tried])
        action = action_of(known, frame.pose, snap) if known else None
        if action is not None:
            result = _try(gate, m.name, action)
            gate.close()
            if result.ok:
                decision = C.Decision(C.FROM_MEMORY, gate.chosen, result, note=f"trusted {known}")
                self._agent_decided(m, ep, decision, now)
                return
            self._event("INFO", C.EV_ACT, f"memory {known} does not fit now: {result.detail}", m.name)
            self._agent_log(m, ep, now, "memory_refused", source=C.FROM_MEMORY, tools=_calls(gate))
            gate = ep.gate = FrozenGateway(frame)
        ep.job = self._agent_runner().ask(m.name, gate, snap)

    def _agent_gathers(self, m, ep: Episode, now: float) -> bool:
        """무엇을 해 본 뒤 다시 물을 때는 선 자리의 지도가 STEADY_MAPS장 모이기를 기다린다. 처음에는 기다리지 않고, 있는 만큼으로 묻는다
        (BLOCKED를 보고하면 바로 묻는다). 지도가 끊겼으면 기다려도 소용없다."""
        local = self._agent_book().local.get(m.name)
        coming = local is not None and now - local.lmap.at <= self.params.agent_map_age_s
        if ep.gather is None and ep.tried:
            ep.gather = now + STEADY_S
        if ep.gather is not None and now < ep.gather and coming and len(self._agent_standing_maps(m, now)) < STEADY_MAPS:
            ep.phase, ep.job = ASKING, None
            return True
        ep.gather = None
        return False

    def _agent_poll(self, m, ep: Episode, now: float) -> None:
        job, p = ep.job, self.params
        if job is None:
            if self._agent_barred(m):  # PAUSE가 풀리면 그때의 모습으로 묻는다(goal이 없으면 틱이 놓는다)
                if ep.look is not None:
                    ep.look[1].cancel()
                    ep.look, ep.gather = None, now
            elif ep.look is not None:
                self._agent_looking(m, ep, now)
            elif ep.gather is not None:
                self._agent_ask(m, ep, now)
            return
        limit = ep.asked_at + p.agent_timeout_s + p.agent_more_s * (C.MAX_TOOL_CALLS - 1) + ANSWER_SLACK_S  # 일꾼이 다시 고르느라 더 받을 수 있는 시간까지
        if not job.done():
            if now > limit:
                job.cancel()
                self._agent_runner().finish(m.name, ep.gate)
                self._agent_late(m, ep, now, "no answer from the advisor")
            return
        decision = job.result()
        # 머리 없는 세계(agent_sync): 벽시계로 걸린 만큼 세계 시간도 지난 뒤에 따른다
        ready = ep.asked_at + decision.latency_s if p.agent_sync else now
        if ready > limit:
            self._agent_runner().finish(m.name, ep.gate)
            self._agent_late(m, ep, now, f"the answer came after {ready - ep.asked_at:.1f} s", decision.talk)
            return  # 시한 뒤에 온 답은 따르지 않는다(룰 복구가 이어받는다)
        if now < ready:
            return
        self._agent_runner().finish(m.name, ep.gate)
        self._agent_decided(m, ep, decision, now)

    def _agent_decided(self, m, ep: Episode, d: C.Decision, now: float) -> None:
        ep.calls += d.calls
        chosen, least = ep.gate.chosen, ep.gate.least_short()
        if least is not None:  # 받아들인 답이 없다: 돌 자리만 모자란 답 가운데 가장 덜 모자란 것을 쓴다(두 로봇을 함께 움직이는 답, agent_pair)
            chosen = least[1]
        self._agent_log(m, ep, now, "decision", sent=ep.sent, looked_s=round(ep.asked_at - ep.looked_at, 3), source=d.source, model=self._agent_model(d),
                        tools=_calls(ep.gate), chosen=_said(chosen), short_m=least and round(least[0], 4),
                        handoff=d.handoff, note=d.note, talk=d.talk, latency_s=round(d.latency_s, 3), calls=d.calls,
                        input_tokens=d.input_tokens, output_tokens=d.output_tokens, cost_usd=d.cost_usd)
        for tool, args, status, why in ep.gate.calls:
            if status != C.ACCEPTED:
                self._event("INFO", C.EV_REFUSED, f"{d.source or '-'} {tool} {args} {status}: {why}", m.name)
                if least is not None and C.Action(tool, args) == chosen:
                    continue  # 이제 실행한다: 그 결과로 적는다(_agent_apply)
                ep.tried.append({"tool": tool, "args": args, "result": f"{status}: {why}" if "stuck_steps" in args else status, "solved": False,
                                 "method": method_of(C.Action(tool, args), ep.at), "source": d.source})
        detail = (f"{d.source or '-'} {chosen.tool if chosen else 'none'} "
                  f"{chosen.args if chosen else ''} in {d.latency_s:.2f} s, calls {d.calls}"
                  f"{', ' + d.handoff if d.handoff else ''}{': ' + d.note[:200] if d.note else ''}"
                  f"{f'; no answer gives room to turn, runs the least short one ({least[0] * 100:.1f} cm)' if least else ''}")
        self._event("INFO", C.EV_DECISION, detail, m.name)
        if d.source in (C.FROM_LLM, C.FROM_FAKE):
            usage = self._agent_runner().usage()
            if usage:
                self._event("INFO", C.EV_USAGE, " ".join(f"{k}={v}" for k, v in sorted(usage.items())),
                            m.name)
        if least is not None:
            self._agent_apply(m, ep, chosen, d.source or C.FROM_LLM, now)
            return
        if chosen is None or d.handoff:
            self._agent_handoff(m, ep, now, d.handoff or C.NO_ACTION, d.note or "no tool chosen")
            return
        self._agent_apply(m, ep, chosen, d.source or C.FROM_LLM, now)

    def _agent_model(self, d: C.Decision) -> str:
        """기록에 적을 모델 이름. 모델에 묻지 않았으면 빈 글."""
        return self.params.agent_model if d.source == C.FROM_LLM and d.calls else ""

    def _agent_late(self, m, ep: Episode, now: float, note: str, talk=()) -> None:
        """답이 시한 안에 오지 않았다(뒤에 온 답은 따르지 않는다)."""
        self._agent_log(m, ep, now, "decision", sent=ep.sent, source="", tools=_calls(ep.gate), chosen=None, handoff=C.TIMEOUT,
                        note=note, talk=list(talk), latency_s=round(now - ep.asked_at, 3), looked_s=round(ep.asked_at - ep.looked_at, 3))
        self._agent_handoff(m, ep, now, C.TIMEOUT, note)

    def _agent_log(self, m, ep: Episode, now: float, what: str, **more) -> None:
        book = self._agent_book()
        if what == "decision" and (frame := ep.gate and ep.gate.frame):
            more.update(pose=[round(v, 5) for v in frame.pose], near=frame.near and frame.near.local.saved(),
                        older=[v.local.saved() for v in getattr(frame.near, "views", ())[1:]],
                        asides={name: {"pose": [round(v, 5) for v in f.pose], "near": f.near and f.near.local.saved(), "lost": f.lost}
                                for name, f in frame.asides.items()})
        book.log.write(t=round(now, 3), run=book.run_id, robot=m.name, what=what, trigger=ep.trigger, asked_at=round(ep.asked_at, 3),
                       attempt=ep.tries + 1, **more)

    # ---- 행동 ----
    def _agent_apply(self, m, ep: Episode, action: C.Action, source: str, now: float) -> None:
        frozen = ep.gate.frame.pose if ep.gate is not None else (m.x, m.y, m.yaw)
        if _moved(frozen, (m.x, m.y, m.yaw), FROZEN_MOVE_M):
            self._agent_failed_try(m, ep, now, f"moved while deciding, {action.tool} was for the old pose")
            return
        frame = self._agent_frame(m, ep, now, asides=action.tool == C.MAKE_WAY)  # 묻는 사이(최대 몇 초) 둘레가 바뀌었을 수 있다: 지금 모습으로 다시 본다
        trouble = refusal(frame, action)
        if trouble:  # 다음 물음에 알려 준다: 안 적으면 모델이 같은 답을 되풀이한다(12-24 두 대 장면 C2 · Z1)
            ep.tried.append({"tool": action.tool, "args": dict(action.args), "result": f"accepted, but nothing moved: just before it started, {trouble}",
                             "solved": False, "method": method_of(action, (m.x, m.y, m.yaw)), "source": source})
            self._agent_failed_try(m, ep, now, f"{action.tool} no longer fits: {trouble}")
            return
        ep.action, ep.source = action, source
        ep.method = method_of(action, (m.x, m.y, m.yaw))
        ep.tried.append({"tool": action.tool, "args": dict(action.args), "result": C.ACCEPTED,
                         "solved": None, "method": ep.method, "source": source})
        self._event("INFO", C.EV_ACT, f"{source} {action.tool} {action.args}", m.name)
        tool, args = action.tool, action.args
        if tool == C.DETOUR:
            self._agent_detour(m, ep, now)
            return
        if m.goal is not None and m.goal.kind != AGENT_GOAL:
            self._cancel_goal(m)
        ep.phase, ep.goal_id, ep.legs, ep.road, ep.leg_done, ep.side = ACTING, 0, (), (), None, None
        if tool == C.BACK_UP:
            self._agent_back(m, ep, float(args["distance_m"]), now)
        elif tool == C.DRIVE:
            ep.legs = drive.parse(args["steps"])
            self._agent_next_leg(m, ep, now)
        elif tool == C.MOVE_TO:
            self._agent_go(m, ep, frame, float(args["x"]), float(args["y"]), now)
        elif tool == C.WAIT:
            ep.until = now + float(args["seconds"])
        elif tool == C.RELOCALIZE:
            self._out.append(RelocalizeCmd(m.name))
            ep.moved, ep.until = True, now + RELOCALIZE_S
        elif tool == C.MAKE_WAY and args["to"] == C.STEPS:
            self._agent_pair_start(m, ep, self._robots[args["other_robot"]], args, now)
        elif tool == C.MAKE_WAY and args["to"] != C.PARKING:
            self._agent_aside(m, ep, frame, self._robots[args["other_robot"]], args["to"], now)
        elif tool == C.MAKE_WAY:
            ep.aside, held = False, ep.held
            ep.held = tuple(n for n in held if n != args["other_robot"])  # 붙어 세운 로봇을 이제 주차 칸으로 보낼 수도 있다
            other = self._robots.get(args["other_robot"])
            if other is None or not self._to_parking(other, "INFO", "AGENT_MAKE_WAY",
                                                     f"makes way for {m.name}, goes to", clear_of=m):
                ep.held = held
                self._agent_failed_try(m, ep, now, "no way to send the other robot aside")
                return
            ep.other, ep.other_at = other.name, (other.x, other.y)
            ep.until = now + 20.0
        else:
            self._agent_failed_try(m, ep, now, f"{tool} cannot run")

    def _agent_back(self, m, ep: Episode, d: float, now: float, path: tuple = ()) -> None:
        """길 없이 거리만 보내면 로봇은 Nav2 BackUp으로 뒤의 물체를 보며 곧게 간다. 휘는 후진만 길을 준다(로봇의
        FollowPathReverse. 실물 설정은 그 충돌 검사를 끄므로 관제가 가는 동안 새 지도로 남은 길을 본다). agent_touch를 켜면
        AGENT_BACK 이동으로 보낸다(점 둘이면 곧은 후진)."""
        speed = self.params.retreat_speed_mps
        ep.goal_id = self._next_goal_id()
        if self.params.agent_touch:
            at = (m.x, m.y, m.yaw)
            path = path or (at, (*back_point(at, d), m.yaw))
            self._out.append(MoveCmd(m.name, ep.goal_id, "AGENT_BACK", *path[-1], path, True, FOLLOW_PATH, self._goal_priority(m)))
        else:
            self._out.append(RetreatCmd(m.name, ep.goal_id, d, speed, path))
        self._agent_goal(m, ep.goal_id, RETREAT_MODE)
        ep.until = now + d / max(speed, 0.01) + ACT_SLACK_S

    def _agent_go(self, m, ep: Episode, frame: Frame, tx: float, ty: float, now: float) -> None:
        x, y = m.x, m.y
        mode = move_mode(frame, tx, ty)
        heading = math.atan2(ty - y, tx - x)
        ep.goal_id = self._next_goal_id()
        path = () if mode == NAV_GOAL else ((x, y, heading), (tx, ty, heading))
        self._out.append(MoveCmd(m.name, ep.goal_id, "AGENT", tx, ty, heading, path, True,
                                 NAV_GOAL if mode == NAV_GOAL else FOLLOW_PATH,
                                 self._goal_priority(m)))
        self._agent_goal(m, ep.goal_id, mode)
        ep.until = now + math.dist((x, y), (tx, ty)) / MOVE_SPEED_MPS + ACT_SLACK_S

    # ---- 다른 로봇을 통로 한쪽에 붙어 서게 하기(make_way의 left · right). 막힌 로봇은 그동안 서 있다 ----
    def _agent_aside(self, m, ep: Episode, frame: Frame, other, side: str, now: float) -> None:
        _, way = aside.plan(frame.asides[other.name], side)
        self._agent_hold_aside(ep, other)
        near = self._agent_near(other, now) if self.params.agent_touch else None
        ep.road, ep.beside = way.road, near.beside() if near is not None else {}
        ep.goal_id = self._next_goal_id()
        self._event("INFO", "AGENT_MAKE_WAY", f"makes way for {m.name}, stands along its {side} side at "
                    f"({way.spot[0]:.3f}, {way.spot[1]:.3f})", other.name)
        self._out.append(MoveCmd(other.name, ep.goal_id, "AGENT", *way.path[-1], way.path, True, FOLLOW_PATH,
                                 self._goal_priority(other)))
        self._set_goal(other, Goal(AGENT_GOAL, ep.goal_id, 0, other.node, FOLLOW_PATH))
        ep.until = now + sum(leg.m for leg in way.legs) / MOVE_SPEED_MPS + ACT_SLACK_S

    @staticmethod
    def _agent_hold_aside(ep: Episode, other) -> None:
        """이제 비켜 서게 할 로봇을 붙잡는다."""
        ep.other, ep.other_at, ep.aside, ep.asides = other.name, (other.x, other.y), True, ep.asides + 1
        ep.again = other.name in ep.held
        ep.held = (*(n for n in ep.held if n != other.name), other.name)

    def _agent_aside_acting(self, m, ep: Episode, now: float) -> None:
        """비켜 서는 로봇이 가는 동안: 그 로봇의 새 지도로 남은 길을 보고, 멈춰야 하면 세운다."""
        other = self._robots.get(ep.other)
        if other is None or not self._agent_can_move(other) or other.goal is None or other.goal.id != ep.goal_id:
            why = "it cannot move now"
        elif trouble := self._agent_watch_road(other, ep, now):
            why = f"stopped on the way: {trouble}"
        else:
            why = "it did not get there in time" if now >= ep.until else ""
        if why:
            self._agent_failed_try(m, ep, now, f"{ep.other}: {why}")

    def _agent_aside_done(self, m, ep: Episode, success: bool, reason: str, now: float) -> None:
        """비켜 서는 로봇의 이동이 끝났다."""
        other = self._robots[ep.other]
        self._clear_goal(other)
        ep.road, ep.goal_id = (), 0
        if not success:
            self._agent_failed_try(m, ep, now, f"{other.name} ended {reason or 'failed'}")
            return
        ep.aside = False  # 다 비켜 섰다: 뒤에 무엇이 실패해도 놓지 않는다
        self._agent_stood_aside(m, ep, other, now)

    def _agent_stood_aside(self, m, ep: Episode, other, now: float) -> None:
        """other가 다 비켜 섰다. 막힌 로봇이 이제 원래 길로 갈 수 있으면 보내고, 아니면 어디에 섰는지 적어 바로 다시 묻는다
        (막힌 로봇은 아직 움직이지 않았으므로 시도 수에 세지 않는다. 대신 ASIDES_MAX번까지만 시킨다)."""
        if not self._agent_cannot_turn(m, now):
            self._agent_verify(m, ep, now)
            return
        ep.tried[-1].update(solved=False, result=f"accepted: {other.name} now stands at ({other.x:.2f}, {other.y:.2f}) facing "
                            f"{math.degrees(other.yaw):.0f} deg; the stuck robot has not moved since")
        self._event("INFO", C.EV_ACT, f"{other.name} stands aside at ({other.x:.3f}, {other.y:.3f}), asks again", m.name)
        self._agent_place(m, ep, now, ASK)

    def _agent_stop_aside(self, ep: Episode, names: tuple | None = None) -> None:
        """비켜 서러 가던 로봇을 세우고 놓아준다. names를 안 주면 지금 시킨 로봇만(먼저 붙어 서 있던 로봇은 그대로 붙잡아 둔다)."""
        keep = names is None and ep.again
        names = ((ep.other,) if ep.aside else ()) if names is None else names
        ep.aside, ep.side, ep.held = False, None, ep.held if keep else tuple(n for n in ep.held if n not in names)
        for name in names:
            other = self._robots.get(name)
            if other is not None and other.goal is not None and other.goal.kind == AGENT_GOAL and name not in self._agent_book().eps:
                self._cancel_goal(other)

    # ---- drive: 단계마다 goal 하나 ----
    def _agent_next_leg(self, m, ep: Episode, now: float) -> None:
        leg, ep.legs, ep.leg_done = ep.legs[0], ep.legs[1:], None
        at = (m.x, m.y, m.yaw)
        ep.road = tuple(drive.place(at, q) for q in drive.shape(leg))
        near = self._agent_near(m, now) if self.params.agent_touch else None
        ep.beside = near.beside() if near is not None else {}
        way = [drive.place(at, q) for q in drive.road(leg)]
        path = tuple(way[:-1:2] + way[-1:]) if leg.bend else (way[0], way[-1])
        if leg.way < 0:
            self._agent_back(m, ep, leg.m, now, path if leg.bend else ())
            return
        x, y, yaw = way[-1]
        ep.goal_id = self._next_goal_id()
        self._out.append(MoveCmd(m.name, ep.goal_id, "AGENT", x, y, yaw, path, True, FOLLOW_PATH,
                                 self._goal_priority(m)))
        self._agent_goal(m, ep.goal_id, FOLLOW_PATH)
        ep.until = now + leg.m / MOVE_SPEED_MPS + ACT_SLACK_S

    def _agent_go_on(self, m, ep: Episode, now: float) -> None:
        """앞 단계가 끝났다. 실제로 선 자세와 그 뒤에 만든 지도로 남은 단계를 다시 검사한 뒤 이어서 간다."""
        local = self._agent_book().local.get(m.name)
        fresh = local is not None and local.lmap.at >= ep.leg_done
        if now < ep.leg_done + GO_ON_S or (not fresh and now < ep.leg_done + GO_ON_WAIT_S):
            return
        trouble = "no new map came" if not fresh else drive.check(self._agent_frame(m, ep, now), ep.legs, inside_held)
        if trouble:
            self._agent_failed_try(m, ep, now, f"stopped before '{drive.write(ep.legs)}': {trouble}")
            return
        self._agent_next_leg(m, ep, now)

    def _agent_watch_road(self, m, ep: Episode, now: float) -> str:
        """가는 동안: 남은 길(도는 중이면 남은 각도까지)에 새로 들어온 것이 있으면 까닭, 없으면 빈 글."""
        near, at = self._agent_near(m, now), (m.x, m.y, m.yaw)
        if near is None:
            return "the robot's local costmap stopped coming"
        k = nearest_on(ep.road, at)
        rest = [(0.0, 0.0, 0.0), *(drive.body_frame(at, q) for q in ep.road[k:])]
        if not self.params.agent_touch:
            return near.sweep(rest, STOP_GAP_M)
        # 로봇은 이 길을 odom 틀로 간다(pode_fsm). 그래서 앞으로의 움직임은 지금 몸에 길의 남은 모양을 붙인 것이다. 지도에 놓인 길과
        # 지금 보고 자세를 견주면, 자세가 1 ~ 2 mm 떨리거나 AMCL이 옮겨진 것이 붙어 선 진열대에 다가가는 것으로 잡힌다(12-24 녹화에서
        # 본 수의 1할). 진열대 · 벽은 물을 때의 검사처럼 단계를 시작한 때의 거리와 견준다. 가까이 있지 않은 것은 지도에 놓인 길로도 본다
        ahead = [drive.body_frame(ep.road[k], q) for q in ep.road[k:]]
        return near.sweep(ahead, STOP_GAP_M, was=ep.beside) or near.sweep(rest, STOP_GAP_M, far_only=True, was=ep.beside)

    def _agent_detour(self, m, ep: Episode, now: float) -> None:
        """룰 복구의 막힘 표시 · 다른 길 찾기(_mark_blocked)를 지금 쓴다. 물러나기가 따르면 확인 단계에서 달린다."""
        route = m.route
        if route is None or route.done >= len(route.edges):
            self._agent_failed_try(m, ep, now, "no way ahead to give up")
            return
        behind = self._behind_on_the_way_back(m)
        if behind:  # 룰 복구(_blocked_tick)와 같다: 물러날 길에 로봇이 있으면 표시 · 물러나기를 하지 않는다
            self._agent_failed_try(m, ep, now, f"{behind} is behind on the way back")
            return
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)
        point = self._obstacle_point(m)
        other = self._robot_at(m, point) if point is not None else None
        self._mark_blocked(m, now, None if other is not None else point, ep.goal_edges)
        self._agent_verify(m, ep, now)

    def _agent_goal(self, m, goal_id: int, mode: str) -> None:
        route = m.route
        if (ep := self._agent_book().eps.get(m.name)) is not None:  # 비켜 주는 다른 로봇에게는 제 막힘이 없다
            ep.moved = True
        self._set_goal(m, Goal(AGENT_GOAL, goal_id, route.done if route is not None else 0, m.node, mode))

    def _agent_result(self, robot, goal_id, success, reason) -> bool:
        if not self._agent_on():
            return False
        now, m = self._clock(), self._robots.get(robot)
        estopped = m is not None and not success and (reason == RESULT_ESTOP or self._estop_excused(m))
        for ep in list(self._agent_book().eps.values()):
            if ep.phase != ACTING:
                continue
            mine = ep.side.goal_id if ep.side is not None else ep.goal_id if ep.aside else 0
            if mine and goal_id == mine and robot == ep.other:
                if estopped:
                    self._clear_goal(m)
                    self._agent_let_go(self._robots[ep.robot], ep, now, f"{robot} is in an emergency stop")
                elif ep.side is not None:
                    self._agent_side_ended(ep, success, reason, now)
                else:
                    self._agent_aside_done(self._robots[ep.robot], ep, success, reason, now)
                return True
        ep = self._agent_book().eps.get(robot)
        if ep is None or ep.phase != ACTING or not ep.goal_id or goal_id != ep.goal_id:
            return False
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._clear_goal(m)
        ep.road = ()
        if estopped:  # 비상정지에 걸린 움직임은 실패한 시도로 세지 않는다(ES-09). 풀리면 룰이 남은 길을 다시 보낸다
            self._agent_let_go(m, ep, now, "an emergency stop")
            return True
        if success and ep.legs:
            ep.goal_id, ep.leg_done = 0, now
        elif success and ep.side is not None:
            ep.goal_id = 0
            if ep.side.done:  # 아니면 다른 로봇이 설 때까지 기다린다
                self._agent_pair_done(m, ep, now)
        elif success:
            self._agent_verify(m, ep, now)
        else:
            self._agent_failed_try(m, ep, now, f"{ep.action.tool} ended {reason or 'failed'}")
        return True

    def _agent_acting(self, m, ep: Episode, now: float) -> None:
        tool = ep.action.tool
        if ep.side is not None:
            self._agent_pair_acting(m, ep, now)
            return
        if tool == C.MAKE_WAY and ep.aside:
            self._agent_aside_acting(m, ep, now)
            return
        if ep.leg_done is not None:
            self._agent_go_on(m, ep, now)
            return
        if ep.road:
            trouble = self._agent_watch_road(m, ep, now)
            if trouble:
                self._agent_failed_try(m, ep, now, f"stopped on the way: {trouble}")
                return
        if tool == C.MAKE_WAY:
            other = self._robots.get(ep.other)
            moved = other is not None and math.dist((other.x, other.y), ep.other_at) >= MAKE_WAY_MOVED_M
            if moved or now >= ep.until:
                self._agent_verify(m, ep, now)
            return
        if now < ep.until:
            return
        if tool in (C.WAIT, C.RELOCALIZE):
            self._agent_verify(m, ep, now)
            return
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)
        self._agent_failed_try(m, ep, now, f"{tool} did not end in time")

    # ---- 풀렸나 ----
    def _agent_cannot_turn(self, m, now: float) -> str:
        """원래 길을 다시 보내면 안 되는 까닭(보내도 되면 빈 글). 넓은 구역에서는 Nav2가 제자리에서 돌고 떠나므로
        돌 자리가 있어야 한다. 물러나기와, 급행 · 도크 · 금지 구역 안의 정해진 길은 돌지 않고 곧게 간다."""
        zone, route = self.site.zone_at(m.x, m.y), m.route
        if zone is None or self.site.zones[zone].kind != SHARED or m.avoid.retreat_to:
            return ""
        lane = (route is not None and not route.stale and not route.finished
                and route.edges[route.done].mode != NAV_GOAL)
        if lane and in_keepout(self.site, m.x, m.y):
            return ""
        near = self._agent_near(m, now)
        room = turn_room(self.site, near)
        if room is None:
            return "the route was not sent: the surroundings are unknown (the robot's local costmap is missing or old)"
        return "" if room >= TURN_ROOM_M else (
            f"the route was not sent: no room to turn on the spot ({max(0.0, TURN_ROOM_M - room) * 100:.1f} cm short)")

    def _agent_verify(self, m, ep: Episode, now: float) -> None:
        self._agent_place(m, ep, now, GO)

    def _agent_resume(self, m, ep: Episode, now: float) -> None:
        trouble = (ep.fixes and self._agent_stand_in_a_held_zone(m, ep)) or self._agent_cannot_turn(m, now) or (
            ep.fixes and self._agent_faces_away(m, now))
        if trouble:
            self._agent_failed_try(m, ep, now, trouble)
            return
        ep.phase, ep.verify_at = VERIFYING, (m.x, m.y)
        ep.until = now + self.params.agent_verify_s
        m.retry_at = now  # 원래 길을 지금 자리에서 다시 보낸다
        self._agent_book().still.pop(m.name, None)

    def _agent_verifying(self, m, ep: Episode, now: float) -> None:
        p = self.params
        route = m.route
        gone = math.dist((m.x, m.y), ep.at[:2]) >= p.agent_solved_m
        passed = route is not None and route.done > ep.done_at
        if gone or passed or (route is None and m.goal is None and m.dest is None):
            self._agent_solved(m, ep, now)
            return
        if self._agent_still_for(m, now) >= p.agent_still_s - 1e-9:
            self._agent_failed_try(m, ep, now, f"still again for {p.agent_still_s:.0f} s")
            return
        if now >= ep.until:
            if self._agent_normal(m, now) and m.goal is not None:
                self._agent_released(m, ep, now)  # 교통 대기처럼 정상으로 서 있다: 풀렸는지 모른다
            else:
                self._agent_failed_try(m, ep, now, "no progress while checking")

    def _agent_solved(self, m, ep: Episode, now: float) -> None:
        book = self._agent_book()
        ep.tried[-1]["solved"] = True
        book.memory.add(Record(book.run_id, m.name, ep.situation, ep.method, SOLVED, ep.source, now,
                               round(now - ep.started, 2)))
        self._event("INFO", C.EV_SOLVED, f"{ep.action.tool} ({ep.source}) after {ep.tries + 1} "
                    f"tries in {now - ep.started:.1f} s", m.name)
        del book.eps[m.name]
        self._agent_pass(m, ep, now)
        book.fails.pop(m.name, None)
        book.still.pop(m.name, None)

    def _agent_released(self, m, ep: Episode, now: float) -> None:
        """확인 끝에 정상 대기로 서 있다. 풀렸는지 모르니 기억에 적지 않고 맡기만 푼다."""
        book = self._agent_book()
        if ep.tried and ep.tried[-1]["solved"] is None:
            ep.tried[-1]["solved"] = False
        self._event("INFO", C.EV_RELEASED, f"{ep.action.tool if ep.action else '-'} ({ep.source}): stands in a "
                    f"normal wait after {now - ep.started:.1f} s, not counted as solved", m.name)
        del book.eps[m.name]
        self._agent_pass(m, ep, now)
        book.still.pop(m.name, None)

    def _agent_failed_try(self, m, ep: Episode, now: float, why: str) -> None:
        book, p = self._agent_book(), self.params
        self._agent_log(m, ep, now, "try_failed", source=ep.source, chosen=_said(ep.gate and ep.gate.chosen), why=why)
        if ep.tried and ep.tried[-1]["solved"] is None:
            ep.tried[-1]["solved"] = False
            ep.tried[-1]["result"] = f"accepted, not solved: {why}"
            book.memory.add(Record(book.run_id, m.name, ep.situation, ep.method, FAILED, ep.source, now))
        if ep.phase == ACTING and ep.action.tool == C.MAKE_WAY:
            self._agent_stop_aside(ep)  # 이미 붙어 서 있는 로봇은 막힌 로봇의 다른 시도가 실패해도 그대로 둔다
        if m.goal is not None and m.goal.kind != AGENT_GOAL and ep.phase == VERIFYING:
            self._cancel_goal(m)  # 확인 중 다시 막힌 원래 goal은 멈추고 다시 묻는다
        elif m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)
        ep.tries += 1
        if ep.tries >= p.agent_max_tries:
            self._agent_place(m, ep, now, GIVE_UP, f"{ep.tries} tries: {why}")
            return
        self._event("WARN", C.EV_RETRY, f"try {ep.tries + 1}: {why}", m.name)
        self._agent_place(m, ep, now, ASK)

    # ---- 넘기기 ----
    def _agent_handoff(self, m, ep: Episode, now: float, why: str, note: str) -> None:
        book = self._agent_book()
        self._event("WARN", C.EV_HANDOFF, f"{why}: {note}"[:200], m.name)
        self._agent_stop_aside(ep)
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)
        book.eps.pop(m.name, None)
        book.rest[m.name] = now + self.params.agent_rest_s
        book.still.pop(m.name, None)
        if self._agent_unsafe_to_hand_over(m, ep):
            self._agent_isolate(m, note)
        elif ep.resume is not None:
            ep.resume()  # 가로챈 실패를 룰 복구가 센다(_goal_failed)
        elif m.goal is None:
            m.retry_at = now  # 행동으로 멈춘 원래 길을 다시 보낸다(이제 룰 복구가 지켜본다)
        self._agent_pass(m, ep, now)

    def _agent_drop(self, m, ep: Episode, now: float, why: str) -> None:
        book = self._agent_book()
        if ep.gate is not None:
            self._agent_runner().finish(m.name, ep.gate)
        if ep.look is not None:
            ep.look[1].cancel()  # 줄 서 있던 계산이 다른 로봇의 계산을 막지 않게
        self._event("WARN", C.EV_HANDOFF, f"lost: {why}", m.name)
        self._agent_stop_aside(ep, ep.held)
        if m.goal is not None and m.goal.kind == AGENT_GOAL:
            self._cancel_goal(m)  # 늦게 온 결과는 이제 아무 goal에도 맞지 않는다
        book.eps.pop(m.name, None)
        book.rest[m.name] = now + self.params.agent_rest_s
        book.still.pop(m.name, None)
        if ep.check is not None and ep.check.job is not None:
            ep.check.job.cancel()  # 줄 서 있던 찾기가 다른 로봇의 찾기를 막지 않게
        if self._agent_unsafe_to_hand_over(m, ep):
            self._agent_isolate(m, why)
        elif ep.resume is not None:
            ep.resume()  # 가로챈 실패를 룰 복구가 센다

    def open_agent(self) -> None:
        """관제 노드가 뜰 때 부른다: 켰으면 에이전트를 미리 띄운다. 끄면 할 일 없음."""
        if not self._agent_on():
            return
        self._agent_runner().warm()
        if self.params.agent_pose_fit > 0.0:
            from fleet_core.agent_recovery import pose_fit
            pose_fit.walls_of(self.site)  # 처음 맡을 때 틱이 0.3 s 멈추지 않게

    def close_agent(self) -> None:
        book = self.__dict__.get("_agent_bk")
        if book is not None and book.runner is not None:
            book.runner.close()
        if book is not None and book.finder is not None:
            book.finder.shutdown(wait=False, cancel_futures=True)


def nearest_on(road, at) -> int:
    """길의 자세들 가운데 at에 가장 가까운 것의 차례(돈 각도까지 본다)."""
    return min(range(len(road)), key=lambda i: math.dist(road[i][:2], at[:2]) + BODY_RADIUS_M * abs(math.remainder(road[i][2] - at[2], math.tau)))


def _came_or_went(was, now, at) -> bool:
    """다른 로봇이 at 곁에서 움직였거나(돌기만 해도), 곁에 나타났거나, 곁에서 사라졌나. 모르는 자세는 None."""
    if was and now and not _moved(was, now, OTHER_STOOD_M, OTHER_STOOD_RAD):
        return False
    return any(p and math.dist(p[:2], at) <= OTHER_NEAR_M for p in (was, now))


def _moved(a, b, reach: float, turn: float = TURN_RAD) -> bool:
    return (math.dist(a[:2], b[:2]) >= reach
            or abs(math.remainder(a[2] - b[2], math.tau)) >= turn)


def _blocker_kind(m) -> str:
    ob = m.report.obstacle
    return ob[2] if ob is not None and len(ob) > 2 else ""


def _public(tried: dict) -> dict:
    return {k: tried[k] for k in ("tool", "args", "result", "solved")}


def _calls(gate) -> list:
    """판단 하나에서 관제에 닿은 도구들(기록용)."""
    return [{"tool": tool, "args": args, "result": status, "why": why} for tool, args, status, why in (gate.calls if gate else ())]


def _said(action: C.Action | None) -> dict | None:
    return {"tool": action.tool, "args": action.args} if action else None


def _try(gate, robot: str, action: C.Action):
    a = action.args
    if action.tool == C.BACK_UP:
        return gate.back_up(robot, float(a["distance_m"]))
    if action.tool == C.MOVE_TO:
        return gate.move_to(robot, float(a["x"]), float(a["y"]))
    if action.tool == C.DRIVE:
        return gate.drive(robot, str(a["steps"]))
    if action.tool == C.WAIT:
        return gate.wait(robot, float(a["seconds"]))
    if action.tool == C.MAKE_WAY:
        return gate.make_way(robot, str(a["other_robot"]), str(a["to"]), *map(str, C.extra_args(C.MAKE_WAY, a).values()))
    if action.tool == C.RELOCALIZE:
        return gate.relocalize(robot)
    return gate.detour(robot)

