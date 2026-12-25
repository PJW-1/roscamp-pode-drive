# ---- 두 로봇을 함께 움직이기(make_way의 steps · stuck_steps, 스위치 agent_pair 기본 끔) ----
# 다른 로봇이 먼저 떠나고, 사이가 벌어진 것이 보이면 막힌 로봇도 떠나 같이 달린다. 막힌 로봇은 단계마다 (1) 지금 지도와 자세로 다시
# 검사하고 (2) 다른 로봇이 앞으로 지날 자리 전체와 pair.APART_M을 두는 때에만 떠난다. 안 되면 다른 로봇이 다 설 때까지 기다린다.
# 가는 동안 두 로봇의 남은 길을 각자의 새 지도로, 두 로봇 사이를 보고 자세로 본다. 하나라도 서야 하면 둘 다 세운다(_agent_failed_try).
# 단계를 보내고(_agent_next_leg) 지켜보는(_agent_watch_road) 것은 drive와 같은 함수다. 다른 로봇의 몫은 Ride, 막힌 로봇의 몫은 Episode에 있다.
from __future__ import annotations

import math
from dataclasses import dataclass, field

from fleet_core.agent_recovery import drive, pair
from fleet_core.agent_recovery.view import inside_held

from .agent_watch import GO_ON_S, GO_ON_WAIT_S, nearest_on

OPEN_M = 0.03  # 떠날 때보다 이만큼 더 벌어져야 막힌 로봇의 첫 단계를 본다


@dataclass
class Ride:
    """다른 로봇이 달리는 몫. 이름이 Episode와 같은 칸은 뜻도 같다."""
    robot: str
    legs: tuple
    source: str
    gap: float  # 떠날 때 두 로봇 중심의 거리
    road: tuple = ()
    beside: dict = field(default_factory=dict)
    leg_done: float | None = None
    goal_id: int = 0
    until: float = 0.0
    done: bool = False  # 제 단계를 다 달리고 섰다
    looked: float = -math.inf  # 막힌 로봇이 떠나도 되는지 마지막으로 본 지도의 시각
    opened: float | None = None  # 두 로봇 사이가 벌어진 것을 처음 본 시각


class AgentPair:
    def _agent_pair_start(self, m, ep, other, args: dict, now: float) -> None:
        self._agent_hold_aside(ep, other)
        ep.side = Ride(other.name, drive.parse(args["steps"]), ep.source, math.dist((m.x, m.y), (other.x, other.y)))
        if args.get("stuck_steps"):
            ep.legs, ep.leg_done = drive.parse(args["stuck_steps"]), now
        self._event("INFO", "AGENT_MAKE_WAY", f"makes way for {m.name}, drives '{args['steps']}'", other.name)
        self._agent_next_leg(other, ep.side, now)

    def _agent_pair_acting(self, m, ep, now: float) -> None:
        side, other, waits = ep.side, self._robots.get(ep.side.robot), ep.leg_done is not None
        silent = [r.name for r in (m, other) if r is not None and now - r.report.last_seen > self.params.comm_timeout_s]
        if other is None or silent:  # 다 선 로봇이라도 어디 있는지 모르면 두 로봇 사이를 볼 수 없다
            self._agent_failed_try(m, ep, now, f"{side.robot}: it is gone" if other is None else f"{silent[0]}: its state stopped coming")
            return
        why = ""
        if not (side.done and waits):  # 다른 로봇의 다음 단계를 보내기 전에 본다
            apart, here = self._agent_apart(m, ep, other, ()), math.dist((m.x, m.y), (other.x, other.y))
            if apart < min(pair.STOP_APART_M, here - 0.005):  # 이미 더 가까이 서 있었으면 더 다가가지만 않으면 된다
                why = f"the two robots would come within {apart:.2f} m"
        if not why and not waits and ep.goal_id:  # 이것도 그 전에 본다: 막힌 로봇이 서야 하면 다른 로봇도 더 보내지 않는다
            why = self._agent_watch_road(m, ep, now)
            why = f"stopped on the way: {why}" if why else "it did not get there in time" if now >= ep.until else ""
        if not why and not side.done and (trouble := self._agent_side_goes_on(m, ep, other, now)):
            self._agent_failed_try(m, ep, now, f"{side.robot}: {trouble}")
            return
        if not why and waits:
            why = self._agent_may_follow(m, ep, other, now)
        if why:
            self._agent_failed_try(m, ep, now, f"{m.name}: {why}")

    # ---- 다른 로봇 ----
    def _agent_side_goes_on(self, m, ep, other, now: float) -> str:
        """달리는 중이면 지켜보고, 단계 사이면 새 지도로 다시 검사해 이어 보낸다. 서야 하면 까닭."""
        side = ep.side
        if not self._agent_can_move(other):
            return "it cannot move now"
        if side.leg_done is None:
            if other.goal is None or other.goal.id != side.goal_id:
                return "it cannot move now"
            if trouble := self._agent_watch_road(other, side, now):
                return f"stopped on the way: {trouble}"
            return "it did not get there in time" if now >= side.until else ""
        fresh = self._agent_map_since(other, side.leg_done)
        if now < side.leg_done + GO_ON_S or (not fresh and now < side.leg_done + GO_ON_WAIT_S):
            return ""
        trouble = "no new map or pose came" if not fresh else drive.check(self._agent_frame_of(other, m, now), side.legs, inside_held)
        if trouble:
            return f"stopped before '{drive.write(side.legs)}': {trouble}"
        self._agent_next_leg(other, side, now)
        return ""

    def _agent_side_ended(self, ep, success: bool, reason: str, now: float) -> None:
        """다른 로봇의 goal 하나가 끝났다."""
        m, side = self._robots[ep.robot], ep.side
        other = self._robots[side.robot]
        self._clear_goal(other)
        side.road, side.goal_id = (), 0
        if not success:
            self._agent_failed_try(m, ep, now, f"{side.robot} ended {reason or 'failed'}")
        elif side.legs:
            side.leg_done = now
        else:
            side.done, ep.aside = True, False  # 다 비켜 섰다: 뒤에 무엇이 실패해도 놓지 않는다
            if ep.leg_done is not None:
                ep.leg_done = now  # 막힌 로봇은 다른 로봇이 선 뒤에 만든 지도로 남은 단계를 본다
            elif not ep.goal_id:
                self._agent_pair_done(m, ep, now)

    def _agent_pair_done(self, m, ep, now: float) -> None:
        """둘 다 섰다(막힌 로봇에게 준 단계가 없었으면 다른 로봇만)."""
        side, ep.side = ep.side, None
        if "stuck_steps" in ep.action.args:
            self._agent_verify(m, ep, now)
        else:
            self._agent_stood_aside(m, ep, self._robots[side.robot], now)

    # ---- 막힌 로봇의 다음 단계 ----
    def _agent_may_follow(self, m, ep, other, now: float) -> str:
        """떠나도 되면 보낸다. 다른 로봇이 가는 동안에는 안 되면 기다리고(빈 글), 다 섰는데도 안 되면 까닭."""
        side, local = ep.side, self._agent_book().local.get(m.name)
        first = ep.legs == drive.parse(ep.action.args["stuck_steps"])
        if not first and now < ep.leg_done + GO_ON_S:
            return ""
        since = ep.leg_done
        if first and not side.done:  # 벌어진 것을 본 뒤의 지도여야 다른 로봇에 가려졌던 것이 들어 있다
            if math.dist((m.x, m.y), (other.x, other.y)) < side.gap + OPEN_M:
                return ""
            if side.opened is None:
                side.opened = now
            since = max(since, side.opened)
        if not self._agent_map_since(m, since):
            return "no new map or pose came" if side.done and now >= ep.leg_done + GO_ON_WAIT_S else ""
        if not side.done:
            if local.lmap.at <= side.looked:
                return ""
            side.looked = local.lmap.at
        # 다른 로봇이 가는 동안에는 다음 단계만 본다: 그 뒤의 자리는 아직 비지 않았을 수 있고, 떠나기 전에 다시 본다
        trouble = drive.check(self._agent_frame(m, ep, now), ep.legs if side.done else ep.legs[:1], inside_held)
        if not trouble and not side.done and self._agent_apart(m, ep, other, ep.legs[:1]) < pair.APART_M:
            trouble = f"{side.robot} still has to pass there"
        if trouble:
            return f"stopped before '{drive.write(ep.legs)}': {trouble}" if side.done else ""
        self._agent_log(m, ep, now, "follows", steps=str(ep.legs[0]), other=side.robot, other_done=side.done,
                        apart_m=round(math.dist((m.x, m.y), (other.x, other.y)), 3))
        self._agent_next_leg(m, ep, now)
        return ""

    def _agent_map_since(self, m, at: float) -> bool:
        """at 뒤에 만든 지도와 at 뒤에 온 자세가 모두 있나."""
        local = self._agent_book().local.get(m.name)
        return local is not None and local.lmap.at >= at and m.health.pose_at is not None and m.health.pose_at >= at

    # ---- 두 로봇 사이 ----
    def _agent_apart(self, m, ep, other, legs) -> float:
        """막힌 로봇이 지금 가는 단계와 legs에서 지날 자리와, 다른 로봇이 앞으로 지날 자리 전체 사이의 가장 짧은 거리."""
        return pair.closest(self._agent_to_come(m, ep, legs), self._agent_to_come(other, ep.side, ep.side.legs))

    @staticmethod
    def _agent_to_come(m, ride, legs) -> list:
        """지금 자리, 가던 단계의 남은 자리, legs를 이어 달릴 때의 자리들."""
        at = (m.x, m.y, m.yaw)
        out = [at]
        if ride.road:
            out += ride.road[nearest_on(ride.road, at):]
            at = ride.road[-1]
        for leg in legs:
            out += [drive.place(at, q) for q in drive.shape(leg)]
            at = out[-1]
        return out
