# ---- 도킹 실패 후 다시 접근 믹스인 ----
from __future__ import annotations

import math

from fleet_core.fleet_map import FOLLOW_PATH, RETREAT
from fleet_core.traffic.mission import DOCKING

from .robots import DockLook
from .routes import Route, free_edge

# 다시 보기(redock_look): 자세 보고가 이만큼 그대로면 완전히 섰다고 본다
LOOK_STILL_S, LOOK_STILL_M, LOOK_STILL_RAD = 1.0, 0.01, math.radians(2.0)
LOOK_OFF_RAD = math.radians(10.0)  # 마커 쪽과 이보다 틀어져 섰으면 돈다(Nav2 yaw_goal_tolerance 0.12 rad보다 크게)
LOOK_NEAR_M = 0.05  # Nav2 xy_goal_tolerance: 앞 자리에서 이 안이면 자리를 옮기지 않고 돌기만 한다
LOOK_TURNS = 2  # 도킹 실패 한 번에 도는 횟수(먼저 앞 자리로 돌아가고, 선 자리에서 다시 맞춘다)


# ---- 도크로 들어가는 FOLLOW_PATH 경로 찾기 ----
def way_in(site, start: str, dock: str) -> list | None:
    direct = site.edge(start, dock)
    if direct is not None:
        return [direct] if direct.mode == FOLLOW_PATH else None
    for first in site.edges_from(start):
        second = site.edge(first.b, dock)
        if first.mode == FOLLOW_PATH and second is not None and second.mode == FOLLOW_PATH:
            return [first, second]
    return None


class Redock:
    # ---- 도킹 실패 횟수 기록 ----
    def _dock_failed(self, m, reason: str = "DOCK_FAILED") -> None:
        if self._estop_excused(m):
            self._estop_forget(m)  # 정지에 걸린 Dock 실패는 세지 않는다 (ES-09 규칙 6)
            return
        m.dock_tries += 1
        m.attempts = m.dock_tries - 1
        m.look = DockLook()
        if reason == "DOCK_FAILED":
            m.watch.redock.key, m.watch.redock.since = True, None
        self._goal_failed(m, reason)

    # ---- 물러났다가 도크로 다시 들어오는 route 만들기 ----
    def _reapproach(self, m) -> bool:
        now = self._clock()
        dock = self.site.stations[m.dest].dock
        out = next((edge for edge in self.site.edges_from(dock) if edge.mode == RETREAT), None)
        back = way_in(self.site, out.b, dock) if out is not None else None
        ep = m.watch.redock
        if ep.since is None:
            ep.since = now
        edges = [out, *back] if back is not None else []
        marked = any(self._blocked.get((edge.a, edge.b), 0.0) > now for edge in edges)
        if (not edges or marked or m.node != dock
                or now - ep.since >= self.params.redock_wait_s):
            ep.clear()
            self._stop_wanting(m)
            return False
        route = Route(dock, edges)
        want = self._take(m, route)
        if want is not None:
            self._wants[m.name] = want
            self._note_wait(m, want)
            return True
        ep.clear()
        m.route, m.phase = route, self._leg_of(m.dest)
        self._event("INFO", "DOCK_REAPPROACH", f"backs to {out.b} and comes in to {dock} again",
                    m.name)
        return True

    # ---- 다시 Dock을 부르기 전: 완전히 서고, 선 자리에서 마커를 보게 돈다(redock_look). 아직이면 True ----
    def _look_again(self, m, dock: str) -> bool:
        front = getattr(self.site, "fronts", {}).get(dock) if self.params.dock_front else None
        if not self.params.redock_look or not m.dock_tries or front is None or m.node != front.node:
            return False
        look, now, heard = m.look, self._clock(), m.report.last_seen
        look.began = now if look.began is None else look.began
        if (look.pose is None or math.dist(look.pose[:2], (m.x, m.y)) > LOOK_STILL_M
                or abs(math.remainder(m.yaw - look.pose[2], math.tau)) > LOOK_STILL_RAD):
            look.pose, look.since = (m.x, m.y, m.yaw), heard
        waited = now - look.began >= self.params.redock_wait_s  # 서지 않거나 자리를 못 쥐어도 끝없이 기다리지 않는다
        if heard - look.since < LOOK_STILL_S and not waited:
            return True
        aim = math.atan2(front.marker_xy[1] - m.y, front.marker_xy[0] - m.x)
        off, gap = math.remainder(aim - m.yaw, math.tau), self._gap(m, front.node)
        if (waited or look.turns >= LOOK_TURNS or not self._on_node(m)
                or (gap <= LOOK_NEAR_M and abs(off) <= LOOK_OFF_RAD)):
            self._event("INFO", "DOCK_LOOK", f"docks into {dock} again, {math.degrees(off):+.0f} deg from the marker"
                        f"{' (did not settle)' if waited else ''}", m.name)
            return False
        # 앞 자리에서 벗어나 섰으면 먼저 앞 자리로 돌아가므로(Nav2가 옮긴다) 그 자리의 방향을 쓴다
        route = Route(dock, [free_edge(self.site, m.x, m.y, front.node), self.site.dock_ins[dock]],
                      aim=aim if gap <= LOOK_NEAR_M else front.yaw)
        self._drop_route(m)
        want = self._take(m, route)
        if want is not None:
            self._wants[m.name] = want
            self._note_wait(m, want)
            return True
        look.turns, look.began, look.pose = look.turns + 1, None, None
        m.route = route
        if m.phase == DOCKING:
            m.phase = self._leg_of(m.dest)
        self._event("INFO", "DOCK_LOOK", f"stands {gap * 100:.0f} cm off {front.node}, {math.degrees(off):+.0f} deg"
                    f" from the marker: turns to it before docking again", m.name)
        self._send(m)
        return True
