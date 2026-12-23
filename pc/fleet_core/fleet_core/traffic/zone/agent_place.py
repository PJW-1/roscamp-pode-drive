# ---- 에이전트 복구의 위치 확인: 보고 자세가 지도와 안 맞는 로봇에 원래 길을 다시 보내지 않는다 ----
# 바퀴가 헛돌거나 물체를 밀면 AMCL이 틀린 자세를 믿기도 한다(12-23 비교 판에서 푼 8번 가운데 6번이 30 ~ 103도 틀린 채
# 원래 길을 달렸다). 묻기 전 · 원래 길을 보내기 전(GO) · 횟수를 다 써 넘기기 전에, 로봇의 local costmap에 보이는 벽이
# 지도와 맞는지 본다(agent_recovery/pose_fit.py).
#   맞는다(agent_pose_fit 이상)          그대로 간다
#   안 맞고 찾은 자세가 확실하다          그 자세를 로봇 AMCL에 보내고(SetPoseCmd), 로봇이 받아 지도와 맞으면 간다
#   안 맞고 확실한 자세가 없다(ep.lost)    원래 길을 보내지 않는다. 에이전트는 더 해 볼 수 있다(움직임은 lidar 지도로 검사하고,
#                                        조금 물러나면 다시 찾아지기도 한다). 끝내 못 고치면 룰 복구에 넘기지 않고 격리한다
#                                        (룰도 틀린 자세로 같은 길을 보내므로)
# 지도가 없어 볼 수 없으면 원래 길은 보내지 않고 다시 묻는다. 끝날 때까지 에이전트가 움직인 뒤의 자세를 못 봤으면(ep.moved:
# 지도 없음 · 움직이는 중 통신 끊김) 모르는 것이므로 이때도 격리한다. 안 움직였으면 전처럼 룰 복구에 넘긴다.
# 찾는 계산은 0.2 ~ 0.7 s라 일꾼 스레드에서 한다
from __future__ import annotations

import math
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass

from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.view import TURN_ROOM_M
from fleet_core.common.commands import SetPoseCmd
from fleet_core.fleet_map.model import NAV_GOAL
from fleet_core.fleet_map.model import RETREAT as RETREAT_MODE
from fleet_core.traffic.mission import POSE_LOST

from .routes import _line

PLACING = "placing"  # Episode.phase: 위치를 보는 중. 관제의 주행과 룰 복구는 손대지 않는다
# 본 다음에 할 일: 묻기, 원래 길 보내기, 룰 복구로 넘기기, 맡기를 놓기(PAUSE 같은 때), 물러난 로봇에 룰이 원래 길을
# 다시 보내기(plan_backup.py. 에이전트를 꺼도 쓴다)
ASK, GO, GIVE_UP, LET_GO, RESEND = "ask", "go", "give_up", "let_go", "resend"
MAP_WAIT_S = 3.0  # 행동이 끝난 뒤에 만든 local costmap을 기다리는 상한
SEARCH_S = 5.0  # 자세 찾기를 기다리는 상한(여러 로봇이 줄을 서도 넉넉하다)
SETTLE_S = 5.0  # 보낸 자세를 로봇이 받아 보고하고 지도와 맞을 때까지
SETTLE_M, SETTLE_RAD = 0.10, math.radians(10)
MAX_FIXES = 2  # 한 막힘에서 자세를 보내는 횟수
STAND_M = 0.05  # 찾은 자세의 중심이 벽 · 진열대에서 이만큼은 떨어져야 한다(몸 옆쪽 반폭 5.6 cm)
FACING_RAD = math.radians(30)


@dataclass
class PoseCheck:
    then: str
    why: str  # 넘기거나 놓는 까닭(GIVE_UP, LET_GO)
    since: float  # 이때부터 잰 지도로 본다
    until: float
    known: tuple = ()  # 찾기를 시작한 때의 보고 자세
    fit: float = 0.0
    job: Future | None = None
    target: tuple = ()  # 로봇에 보낸 자세


class AgentPlace:
    def _agent_place(self, m, ep, now: float, then: str, why: str = "", since: float | None = None,
                     wait_s: float = MAP_WAIT_S) -> None:
        ep.check = PoseCheck(then, why, now if since is None else since, now + wait_s)
        if self.params.agent_pose_fit <= 0.0:
            self._agent_placed(m, ep, now, "")
            return
        ep.phase = PLACING
        self._agent_placing(m, ep, now)

    def _agent_placing(self, m, ep, now: float) -> None:
        c = ep.check
        if c.target:
            self._agent_settling(m, ep, now)
            return
        if c.job is None:
            fit = self._agent_fit(m, c.since)
            if fit is None:
                if now >= c.until:
                    self._agent_placed(m, ep, now, "the route was not sent: the surroundings are unknown, "
                                       "so the pose could not be checked (no local costmap came)")
                return
            ep.lost = fit < self.params.agent_pose_fit
            if not ep.lost:
                ep.moved = False
                self._agent_placed(m, ep, now, "")
                return
            c.fit, c.known = fit, (m.x, m.y, m.yaw)
            c.job, c.until = self._agent_search(m), now + SEARCH_S
        if c.job.done():
            self._agent_found(m, ep, now)
        elif now >= c.until:
            c.job.cancel()
            self._agent_unsure(m, ep, now, f"the search did not end in {SEARCH_S:.0f} s")

    # ---- 맞는 정도와 찾기 ----
    def _agent_fit(self, m, since: float) -> float | None:
        """since부터 잰 지도에서 보고 자세가 맞는 정도. 그런 지도가 없으면 None."""
        near = self._agent_near_since(m, since)
        if near is None:
            return None
        from fleet_core.agent_recovery import pose_fit
        return pose_fit.fit(near, pose_fit.walls_of(self.site))

    def _agent_near_since(self, m, since: float):
        local = self._agent_book().local.get(m.name)
        if local is None or local.lmap.at < since:
            return None
        from fleet_core.agent_recovery.local_map import NearView
        return NearView(local, (m.x, m.y, m.yaw))

    def _agent_search(self, m) -> Future:
        from fleet_core.agent_recovery import pose_fit
        near, walls = self._agent_near_since(m, -math.inf), pose_fit.walls_of(self.site)
        if self.params.agent_sync:
            job = Future()
            try:
                job.set_result(pose_fit.search(near, walls))
            except Exception as exc:
                job.set_exception(exc)
            return job
        book = self._agent_book()
        if book.finder is None:
            book.finder = ThreadPoolExecutor(max_workers=1, thread_name_prefix="agent_pose")
        return book.finder.submit(pose_fit.search, near, walls)

    def _agent_found(self, m, ep, now: float) -> None:
        from fleet_core.agent_recovery.pose_fit import SURE_GAP, carry
        c = ep.check
        try:
            pose, gap = c.job.result()
        except Exception as exc:
            pose, gap = c.known, 0.0
            self._event("WARN", C.EV_POSE, f"the search failed: {exc}"[:200], m.name)
        trouble = ("no other pose is clearly better" if gap < SURE_GAP
                   else "the pose it found is inside a shelf or a wall"
                   if not Scene(self.site, STAND_M).fits(pose[:2], margin=0.0)
                   else f"corrected {ep.fixes} times already" if ep.fixes >= MAX_FIXES else "")
        if trouble:
            self._agent_unsure(m, ep, now, f"{trouble} ({gap:.2f})")
            return
        ep.fixes += 1
        c.target = carry(c.known, pose, (m.x, m.y, m.yaw))  # 찾는 동안 조금 움직였어도 같은 만큼 고친다
        ep.at = carry(c.known, pose, ep.at)  # 자세가 튄 것을 풀려난 것으로 세지 않게
        c.since, c.until = now, now + SETTLE_S
        off, turn = _apart(c.target, (m.x, m.y, m.yaw))
        self._out.append(SetPoseCmd(m.name, *c.target))
        self._event("INFO", C.EV_POSE, f"the walls it sees do not fit the map (fit {c.fit:.2f}): moves the pose "
                    f"{off * 100:.0f} cm, {math.degrees(turn):.0f} deg to ({c.target[0]:.3f}, {c.target[1]:.3f}) "
                    f"(sure {gap:.2f})", m.name)

    def _agent_settling(self, m, ep, now: float) -> None:
        c = ep.check
        off, turn = _apart(c.target, (m.x, m.y, m.yaw))
        fit = self._agent_fit(m, c.since)
        if fit is not None and fit >= self.params.agent_pose_fit and off <= SETTLE_M and turn <= SETTLE_RAD:
            ep.lost = ep.moved = False
            self._agent_stand_in_a_held_zone(m, ep)  # 묻기 전에 선 구역을 쥔다. 못 쥐면 원래 길을 보낼 때 다시 본다
            self._agent_placed(m, ep, now, "")
        elif now >= c.until:
            self._agent_unsure(m, ep, now, f"the robot did not take the pose in {SETTLE_S:.0f} s")

    def _agent_unsure(self, m, ep, now: float, why: str) -> None:
        self._event("WARN", C.EV_POSE, f"the walls it sees do not fit the map (fit {ep.check.fit:.2f}): {why}", m.name)
        self._agent_placed(m, ep, now, f"the route was not sent: the pose is wrong and {why}")

    # ---- 고친 자리가 쥔 구역 밖이면 선 구역을 잡고 길을 새로 고른다. 못 잡으면 까닭 ----
    def _agent_stand_in_a_held_zone(self, m, ep) -> str:
        def outside() -> bool:
            gaps = [self.site.distance_to_zone(m.x, m.y, z) for z in self.grants.held_by(m.name)]
            return min(gaps, default=math.inf) > self.params.outside_zone_m
        if not outside():
            return ""
        self._drop_route(m)
        m.avoid.retreat_to = m.avoid.retreat_via = ""
        ep.done_at = 0
        self._take_where_it_stands(m)
        return "the route was not sent: it stands outside the zones it holds" if outside() else ""

    # ---- 본 다음 ----
    def _agent_placed(self, m, ep, now: float, trouble: str) -> None:
        c, ep.check = ep.check, None
        if c.then == RESEND:
            self._plan_backup_placed(m, ep, now, trouble)
        elif c.then == GIVE_UP:
            self._agent_handoff(m, ep, now, C.TRIES, c.why)
        elif c.then == LET_GO or (m.goal is None and self._agent_barred(m)):
            self._agent_drop(m, ep, now, c.why or "the fleet sends no goals now")
        elif c.then == ASK:
            self._agent_ask(m, ep, now)
        elif trouble:
            self._agent_failed_try(m, ep, now, trouble)
        else:
            self._agent_resume(m, ep, now)

    def _agent_faces_away(self, m, now: float) -> str:
        """자세를 고친 로봇에: 돌지 않고 가는 길(급행 · 도크 · 물러나기)이 보는 방향과 다르고 돌 자리도 없으면 까닭."""
        route = m.route
        if m.avoid.retreat_to:
            edge = self._back_edge(m)
        else:
            edge = None if route is None or route.stale or route.finished else route.edges[route.done]
        if edge is None or edge.mode == NAV_GOAL:
            return ""
        _, yaws = _line([edge], m.x, m.y)
        backs = edge.mode == RETREAT_MODE
        off = abs(math.remainder(yaws[0] + (math.pi if backs else 0.0) - m.yaw, math.tau))
        if off <= FACING_RAD:
            return ""
        near = None if backs else self._agent_near(m, now)
        room = None if near is None else near.turn_room()
        if room is not None and room >= TURN_ROOM_M:
            return ""
        return f"the route was not sent: it faces {math.degrees(off):.0f} deg away from the way and cannot turn there"

    def _agent_unsafe_to_hand_over(self, m, ep) -> bool:
        """보고 자세가 틀렸거나, 에이전트가 움직인 뒤로 맞는지 못 봤거나, 고친 자리의 구역을 못 쥐었다."""
        return (ep.lost or (ep.moved and self.params.agent_pose_fit > 0.0)
                or bool(ep.fixes and self._agent_stand_in_a_held_zone(m, ep)))

    def _agent_isolate(self, m, why: str) -> None:
        """자세를 모르는 채 끝났다. 룰 복구도 그 자세로 길을 보내므로 넘기지 않고 세운다. 쥔 구역은 그대로 둔다."""
        if m.health.fault:  # 다른 까닭으로 이미 섰다: 그 까닭은 두고, 풀 때 위치를 보게만 한다
            m.health.pose_doubt = True
            return
        self._fail(m, POSE_LOST, why)


def _apart(a, b) -> tuple[float, float]:
    return math.dist(a[:2], b[:2]), abs(math.remainder(a[2] - b[2], math.tau))
