# ---- 사람 앞 정지(TT-73)의 기다림 신호: people_wait(Bool) 마지막 값 ----
from __future__ import annotations

import math


class PeopleWait:
    """PeopleStop(pode_people_stop)이 켜져 있는 동안 5 Hz로 늘 내는 기다림 신호(기다리면 참).
    참은 timeout_s 안에 받은 것만 믿는다: controller_server가 꺼져 신호가 끊겨도 저절로 풀린다."""

    def __init__(self, timeout_s: float = 1.0):
        if not timeout_s > 0:
            raise ValueError(f"people_wait_timeout_s must be > 0, got {timeout_s!r}")
        self.timeout_s = timeout_s
        self._flag = False
        self._at = -math.inf

    def see(self, flag: bool, now: float) -> None:
        self._flag, self._at = bool(flag), now

    def active(self, now: float) -> bool:
        return self._flag and now - self._at <= self.timeout_s
