# ---- 다가오면 멈춤(closing_guard)이 막는 동안 정체 시계를 멈추는 믹스인 ----
from __future__ import annotations

import math

from pode_fsm.nav_goal import NavGoal
from pode_fsm.records import Move

# controller 쪽 막기가 내는 상태 글 가운데 막는 중인 것. idle과 그 밖의 글은 막지 않는 것으로 본다
GUARD_ACTIVE = ("stop", "dodge", "wait")
GUARD_FRESH_S = 0.5  # 이만큼 넘게 글이 끊기면 막기가 끝난 것으로 본다


class GuardExcuse:
    def _guard_init(self) -> None:
        self._guard_text = ""
        self._guard_at = -math.inf
        self._guard_prev: float | None = None  # 지난 tick 시각
        self._guard_goal = None  # 지금 정체 구간의 goal
        self._guard_mark = None  # 그 구간을 연 때의 진행(Move는 s, Nav2 목표는 NavGoals의 기준 자리)
        self._guard_used = 0.0  # 그 구간에서 봐준 시간
        self._guard_limited = False
        self._guard_since: float | None = None  # 지금 봐주기를 시작한 때
        self._guard_logs: list[str] = []

    # ---- 노드가 넣는 입력: closing_guard/state 글 ----
    def see_guard(self, now: float, text: str) -> None:
        self._guard_text, self._guard_at = text, now

    def take_guard_logs(self) -> list[str]:
        out, self._guard_logs = self._guard_logs, []
        return out

    def _guard_active(self, now: float) -> bool:
        return self._guard_text in GUARD_ACTIVE and now - self._guard_at <= GUARD_FRESH_S

    # ---- tick마다: 막는 중이면 지난 tick부터 흐른 시간만큼 정체 시계를 늦춘다(구간마다 상한까지) ----
    def _guard_excuse(self, now: float, g, pose) -> None:
        prev, self._guard_prev = self._guard_prev, now
        if not isinstance(g, (Move, NavGoal)) or pose is None:
            self._guard_end(now)
            self._guard_goal = None
            return
        # 진짜 진행: 고정 경로는 길을 따라 nav_progress_m 더 감, Nav2 목표는 구간을 연 자리에서 nav_progress_m(5 cm)
        # 넘게 옮겨 감. 기준 자리의 값만 보면 goal을 다시 보낼 때(NavGoals.send가 지금 자리로 다시 잡음)도 진행이 된다
        same = self._guard_goal is g
        if isinstance(g, Move):
            mark = g.s
            moved = same and mark >= self._guard_mark + self.p.nav_progress_m
        else:
            mark = g.anchor
            if same and self._guard_mark is None:
                self._guard_mark = mark  # 자리 없이 보낸 goal: 처음 자리를 받으면 기준만 잡고 구간은 잇는다
            moved = (same and mark is not None and self._guard_mark is not None
                     and math.dist(mark, self._guard_mark) >= self.p.nav_progress_m)
        if not same or moved:
            self._guard_goal, self._guard_mark = g, mark
            self._guard_used, self._guard_limited = 0.0, False
        cap = self.p.closing_guard_excuse_s
        active = self._guard_active(now) and self._hold is None and self._peer_hold is None
        if active and self._guard_used >= cap:
            if not self._guard_limited:
                self._guard_limited = True
                self._guard_since = None
                self._guard_logs.append("GUARD_EXCUSE limit")
            return
        if not active:
            self._guard_end(now)
            return
        if self._guard_since is None:
            # 봐주기는 이 tick부터 센다(그 전 tick과의 사이는 막기 전일 수 있다)
            self._guard_since = prev = now
            self._guard_logs.append("GUARD_EXCUSE start")
        dt = min(max(0.0, now - prev), cap - self._guard_used)
        self._guard_used += dt
        self._guard_shift(g, now, dt)

    def _guard_end(self, now: float) -> None:
        if self._guard_since is not None:
            self._guard_logs.append(f"GUARD_EXCUSE end after={now - self._guard_since:.1f}s")
            self._guard_since = None

    # ---- 진전 없음 시계: 서 있음(고정 경로), 마지막 진행(Nav2 목표), 막힘 시간 초과, 양보 · 복구 ----
    # 회전 창(turn_from)은 늦추지 않는다: 가드 뒤의 늦은 회전을 진행으로 치지 않게
    def _guard_shift(self, g, now: float, dt: float) -> None:
        def later(t):
            return t if t is None else min(t + dt, now)

        self._stopped_since = later(self._stopped_since)
        if isinstance(g, NavGoal):
            g.anchor_at, g.turned_at = later(g.anchor_at), later(g.turned_at)
        else:
            g.blocked_since = later(g.blocked_since)
        r = self._recovery
        if r is not None:
            r.stood_since, r.follow_since = later(r.stood_since), later(r.follow_since)
            # 양보 대기의 끝도 미룬다(막는 동안 대기가 끝나 물러나거나 막힘을 알리지 않게). 상한 안에서만
            if r.wait_until is not None:
                r.wait_until += dt
