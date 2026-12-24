# ---- 사람 대응표로 피하는 믹스인(person_dodge): 규칙이 끼어드는 동안 Nav2를 멈추고 (v, w)를 직접 낸다 ----
"""사람이 멀거나 줄이기만 하면 되면 Nav2가 몬다. 서기 · 물러남 · 옆으로 피함 · 띠 지나가기가 필요할 때만 규칙(person_pilot)이
끼어들고, 까닭이 release_s 동안 없으면 Nav2 목표를 다시 보낸다. 3초 기다림은 여기(대응표)에서 한 번만 센다: 다 기다렸거나
갈 곳이 없으면 BLOCKED + local_yield=handover로 알리고, 관제는 다시 세지 않고 다음 일을 한다."""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from pode_fsm.backup import CancelBackUp
from pode_fsm.commands import CancelNav, Drive
from pode_fsm.local_yield import BACKUP, HANDOVER, RETRY, WAIT
from pode_fsm.nav_goal import NavGoal
from pode_fsm.person_table import BACK, HELP, SIDE, SLOW, STOP
from pode_fsm.person_watch import PERSON
from pode_fsm.records import Move
from pode_fsm.recovery import Obstacle

HARD = (STOP, BACK, SIDE, HELP)  # 이 대응이면 규칙이 몬다
LEAD_M = 0.05  # 길을 로봇보다 이만큼 뒤에서부터 준다


# ---- 설정(기본 꺼짐) ----
@dataclass(frozen=True)
class DodgeParams:
    enabled: bool = False
    movers: bool = False  # 카메라가 말하지 않은 움직이는 덩어리도 사람으로 본다(person_follow)
    turn_room: bool = False  # 피한 자리에 제자리로 돌 간격을 남긴다(person_table의 turn_m)
    release_s: float = 0.5  # 끼어들 까닭이 이만큼 없으면 Nav2로 돌려준다
    handover_s: float = 0.3  # 넘김이 이만큼 이어지면 관제에 알린다
    stale_s: float = 0.5  # 스캔이나 자세가 이만큼 끊기면 규칙을 쓰지 않는다
    acc: float = 2.0  # 명령 변화율 한도 m/s2 · rad/s2(판정한 판과 같음)


# ---- 규칙이 모는 중 ----
@dataclass
class Driving:
    since: float
    mode: str
    v: float
    w: float
    at: float
    person: tuple[float, float] | None = None
    idle_since: float | None = None
    help_since: float | None = None
    handed: bool = False


class DodgeMoves:
    def _dodge_init(self, params: DodgeParams | None) -> None:
        self.dp = params or DodgeParams()
        self.pilot = None  # PersonPilot. 지도가 오면 노드가 넣는다
        self._drive: Driving | None = None
        self._dodge_live = False  # 이번 tick에 규칙을 쓸 수 있었다: 예전 3초 서기는 쉰다
        self._dodge_slow = False
        self._dodge_input: tuple[float, Sequence[float]] | None = None
        self._dodge_scan_at = self._dodge_at = -math.inf
        self._dodge_t: float | None = None
        self._dodge_line = None
        self._dodge_mover = -math.inf  # 라이다의 움직임만으로 사람으로 본 추적 가운데 마지막으로 알린 것이 시작한 시각

    # ---- 노드가 tick 앞에 넣는 입력: 스캔과 같은 시계의 시각, odom 자세(없으면 None) ----
    def dodge_input(self, t: float, odom: Sequence[float] | None, scan_age: float | None) -> None:
        """scan_age: 이번에 넣은 가장 새 스캔이 찍힌 지 지난 시간. 없으면 None."""
        self._dodge_input = (t, odom) if odom is not None else None
        if scan_age is not None:  # 온 때가 아니라 찍은 때로, 스캔의 시계(t)로 센다: 밀려서 온 스캔으로 몰지 않는다
            self._dodge_scan_at = t - max(scan_age, 0.0)

    # ---- 보고 ----
    def _dodge_step(self) -> str:
        d = self._drive
        if d is None:
            return ""
        if d.handed:
            return HANDOVER
        return {BACK: BACKUP, SIDE: BACKUP, STOP: WAIT, HELP: WAIT}.get(d.mode, RETRY)

    def _dodge_person(self) -> tuple[float, float, str] | None:
        d = self._drive
        return (*d.person, PERSON) if d is not None and d.person is not None else None

    # ---- tick ----
    def _watch_dodge(self, now: float, g, pose, speed, obstacle: Obstacle) -> list:
        self._dodge_live = self._dodge_ready(now, g, pose)
        if not self._dodge_live:
            self._dodge_slow = False
            return self._dodge_end(now, g, pose, obstacle, "lost") if self._drive else []
        a = self._dodge_answer(now, g, pose)
        hard = a.mode in HARD
        near = math.dist(pose[:2], g.target[:2]) <= self.p.arrival_tolerance_m
        # 앞에 지도에 없는 것이 있으면 길을 그대로 따라갈 수 없다: 비켜 가는 것은 Nav2가 한다
        free = hard or ((a.engaged or self._drive is not None) and not near
                        and self.pilot.clear_ahead(pose, a.v, a.w))
        if self._drive is None:
            self._dodge_slow = a.mode == SLOW
            if not (hard or (a.engaged and free)):
                return []
            cmds = self._dodge_take(now, g, speed, a)
        else:
            cmds = []
        d = self._drive
        if hard or a.engaged:
            d.idle_since = None
        elif d.idle_since is None:
            d.idle_since = now
        if not hard and (not free or (d.idle_since is not None
                                      and now - d.idle_since >= self.dp.release_s)):
            return cmds + self._dodge_end(now, g, pose, obstacle, "clear" if free else "nav2")
        return cmds + self._dodge_drive(d, now, a)

    def _dodge_ready(self, now: float, g, pose) -> bool:
        return (self.dp.enabled and self.pilot is not None and pose is not None
                and isinstance(g, (Move, NavGoal)) and self._dodge_input is not None
                and abs(self._dodge_input[0] - self._dodge_scan_at) <= self.dp.stale_s)  # 시계가 뒤로 가도 끊긴 것

    def _dodge_answer(self, now: float, g, pose):
        t, odom = self._dodge_input
        if now - self._dodge_at > self.pp.forget_s:
            self.pilot.table.reset()  # 오래 쉬었다(목표가 없었다): 전에 기다린 것은 잊는다
        self._dodge_path(g, pose)
        dt = 0.0 if self._dodge_t is None else min(max(t - self._dodge_t, 0.0), 0.2)
        self._dodge_at, self._dodge_t = now, t
        self.pilot.pace(dt)
        a = self.pilot.step(t, odom, pose)
        if a.guess and a.began != self._dodge_mover:  # 무엇을 사람으로 봤는지 판이 끝난 뒤 가릴 수 있게 처음 자리를 남긴다
            self._dodge_mover = a.began
            self._person_logs.append(f"PERSON_MOVER at=({a.person[0]:.2f},{a.person[1]:.2f})")
        return a

    # ---- 길: 같은 상대 앞에서 기다린 시간은 길이나 목표가 바뀌어도 이어 센다(표의 상태를 지우지 않는다) ----
    def _dodge_path(self, g, pose) -> None:
        live = self._live_line(g, pose)
        if live is None:
            if self._drive is None:  # 모는 중이면 물러나느라 길에서 멀어졌을 수 있다: 그 길을 그대로 쓴다
                self._dodge_line = None
                self.pilot.set_path((), new=False)
            return
        line, s = live[:2]
        if line is self._dodge_line:
            return
        self._dodge_line = line
        self.pilot.set_path(line.rest(max(s - LEAD_M, 0.0)), new=False, near=True)

    # ---- 끼어들기: 하던 Nav2 주행 · 양보 · 후진을 멈춘다. 사람이 로봇 · 벽 · 예약보다 먼저다 ----
    def _dodge_take(self, now: float, g, speed, a) -> list:
        cmds: list = []
        if self._backup_running:
            self._backup_running = False
            cmds.append(CancelBackUp())
        self._recovery = self._hold = self._peer_hold = None
        self._stopped_since = self._clear_since = None
        self._blocked, self._blocked_points = False, None
        self._drop_hold()
        if isinstance(g, NavGoal):
            g.blocked, g.held_at = False, None
            cmds += self._goals.pause(g)
        else:
            g.waiting_since = g.blocked_since = None
            running, self._nav_running, g.nav_running = self._nav_running, False, False
            self._seq += 1  # 늦게 오는 취소 결과는 seq가 달라 흘려보낸다
            g.seq = self._seq
            if running:
                cmds.append(CancelNav())
        self._dodge_slow = False
        v = min(max(float(speed[0]), 0.0), self.pilot.cap)
        self._drive = Driving(now, a.mode, v, float(speed[1]), now)
        self._dodge_log(a, "on ")
        return cmds

    def _dodge_drive(self, d: Driving, now: float, a) -> list:
        if a.mode != d.mode:
            d.mode = a.mode
            self._dodge_log(a, "")
        d.person = a.person or d.person
        if a.mode != HELP:
            d.help_since, d.handed = None, False
        elif d.help_since is None:
            d.help_since = now
        elif not d.handed and now - d.help_since >= self.dp.handover_s:
            d.handed = True
            self._dodge_log(a, "handover ")
        step = self.dp.acc * min(max(now - d.at, 0.0), 0.1)
        if now <= d.at:
            step = self.dp.acc * 0.05  # 끼어든 첫 tick
        d.v += min(max(a.v - d.v, -step), step)
        d.w += min(max(a.w - d.w, -step), step)
        d.at = now
        return [Drive(d.v, d.w)]

    def _dodge_log(self, a, what: str) -> None:
        who = f"({a.person[0]:.2f},{a.person[1]:.2f})" if a.person is not None else "unseen"
        self._person_logs.append(f"PERSON_DODGE {what}mode={a.mode} person={who}" + " by=lidar" * a.guess)

    # ---- 돌려주기: Nav2 목표를 다시 보낸다 ----
    def _dodge_end(self, now: float, g, pose, obstacle: Obstacle, why: str) -> list:
        d = self._drive
        self._person_logs.append(f"PERSON_DODGE off why={why} after={now - d.since:.1f}s")
        cmds = self._dodge_stop()
        self._stopped_since = None
        if pose is None or not isinstance(g, (Move, NavGoal)):
            return cmds
        if isinstance(g, NavGoal):
            return cmds + self._goals.send(g, now, pose)
        if obstacle(self._ahead(g, pose)):
            g.waiting_since = now  # 라이다에는 아직 있다: 지금 흐름이 기다리고 비킨다
            return cmds
        return cmds + self._send_rest(g, now, pose)

    def _dodge_stop(self) -> list:
        """규칙이 모는 것을 끝내고 선다. 몰고 있지 않았으면 아무것도 내지 않는다."""
        on, self._drive, self._dodge_slow = self._drive is not None, None, False
        return [Drive(0.0, 0.0)] if on else []

    def _slowed(self, limit: float) -> float:
        """길 쪽으로 오는 사람이 있으면(줄임) Nav2 속도 상한을 낮춘다. 0은 제한 없음."""
        if not self._dodge_slow or self._drive is not None:
            return limit
        slow = math.floor(self.pilot.cap * self.pilot.table.cfg.slow_frac * 100.0) / 100.0
        return min(limit, slow) if limit > 0.0 else slow

