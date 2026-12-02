"""cmd_vel에 실물 같은 반응을 입히는 순수 로직: 순수 지연 + 1차 응답(+ 선속도 데드밴드).
시간은 입력을 받은 sim 시각(초)이다. 지연 0, tau 0이면 입력을 그대로 낸다.
"""
from __future__ import annotations

import math
from collections import deque

KEYS = ("v_delay", "v_tau", "w_delay", "w_tau", "v_deadband")


def parse_spec(text: str) -> dict[str, float]:
    """'v_delay=0.03,v_tau=0.05,...' → 값 표. 적지 않은 키는 0. 잘못된 키나 값은 ValueError."""
    spec = dict.fromkeys(KEYS, 0.0)
    for item in text.split(","):
        if not item.strip():
            continue
        key, sep, raw = item.partition("=")
        key = key.strip()
        if not sep or key not in spec:
            raise ValueError(f"cmd_response: bad item {item!r}, keys are {', '.join(KEYS)}")
        try:
            value = float(raw)
        except ValueError:
            raise ValueError(f"cmd_response: {key} must be a number, got {raw!r}") from None
        if not (math.isfinite(value) and value >= 0):
            raise ValueError(f"cmd_response: {key} must be finite and >= 0, got {raw!r}")
        spec[key] = value
    return spec


class Channel:
    """축 하나: 입력 → 지연 → 데드밴드 → 1차 응답."""

    def __init__(self, delay: float = 0.0, tau: float = 0.0, deadband: float = 0.0):
        self.delay, self.tau, self.deadband = delay, tau, deadband
        self._queue: deque[tuple[float, float]] = deque()
        self._held = 0.0
        self._out = 0.0
        self._last: float | None = None
        self._latest: float | None = None  # push · step에서 본 가장 늦은 시각

    def _reset_if_back(self, t: float) -> None:
        # 시계가 뒤로 가면(시뮬 리셋) 처음 상태로
        if self._latest is not None and t < self._latest:
            self._queue.clear()
            self._held = self._out = 0.0
            self._last = self._latest = None
        self._latest = t if self._latest is None else max(self._latest, t)

    def push(self, t: float, value: float) -> None:
        self._reset_if_back(t)
        # 첫 step 전 입력이면 응답 시간을 이 입력부터 센다
        if self._last is None:
            self._last = t
        self._queue.append((t, value))

    def _advance(self, t: float) -> None:
        """지금 잡은 값을 목표로 t까지 응답을 진행한다."""
        target = 0.0 if abs(self._held) < self.deadband else self._held
        dt = 0.0 if self._last is None else max(t - self._last, 0.0)
        self._last = t
        if self.tau <= 0:
            self._out = target
        else:
            self._out += (target - self._out) * (1.0 - math.exp(-dt / self.tau))

    def step(self, t: float) -> float:
        self._reset_if_back(t)
        # 지연이 끝난 입력마다 그 시각까지는 앞 값으로 진행한 뒤 바꾼다(step 사이에 끝나도 시각을 지킨다)
        while self._queue and self._queue[0][0] + self.delay <= t:
            stamp, value = self._queue.popleft()
            due = stamp + self.delay
            if self._last is not None and due > self._last:
                self._advance(due)
            self._held = value
        self._advance(t)
        return self._out


class CmdResponse:
    """선속도, 각속도 두 축."""

    def __init__(self, spec: dict[str, float]):
        self.v = Channel(spec["v_delay"], spec["v_tau"], spec["v_deadband"])
        self.w = Channel(spec["w_delay"], spec["w_tau"])

    def push(self, t: float, v: float, w: float) -> None:
        self.v.push(t, v)
        self.w.push(t, w)

    def step(self, t: float) -> tuple[float, float]:
        return self.v.step(t), self.w.step(t)
