"""가짜 Pode 하트비트 감시. 실제 시계(time.monotonic)로 잰다.

이 노드가 돌지 못한 시간(틱 사이가 STALL_GAP_S보다 벌어진 몫)은
하트비트를 기다린 시간으로 치지 않는다. 보내는 쪽이 같은 프로세스에 있으면(시험)
그쪽도 멈춰 있었고, 깨어나면 쌓인 하트비트가 곧 들어온다.
"""
from __future__ import annotations

STALL_GAP_S = 0.1  # 틱(20 Hz) 사이가 이보다 벌어지면 넘친 몫은 멈춘 시간이다


class BeatWatch:
    def __init__(self, timeout_s: float, now: float):
        self.timeout_s = timeout_s  # 0 이하: 끊김을 보지 않는다
        self._last_beat = now
        self._last_tick = now
        self._stalled = 0.0  # 마지막 하트비트 뒤 이 노드가 멈춰 있던 시간

    def beat(self, now: float) -> None:
        self._last_beat = now
        self._stalled = 0.0

    def tick(self, now: float) -> None:
        self._stalled += max(0.0, now - self._last_tick - STALL_GAP_S)
        self._last_tick = now

    def lost(self, now: float) -> bool:
        return 0 < self.timeout_s < now - self._last_beat - self._stalled
