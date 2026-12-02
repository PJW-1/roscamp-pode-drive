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

    def push(self, t: float, value: float) -> None:
        self._queue.append((t, value))

    def step(self, t: float) -> float:
        # 지연이 지난 입력 중 가장 최근 것을 잡는다(그 전 입력은 버린다)
        while self._queue and self._queue[0][0] <= t - self.delay:
            self._held = self._queue.popleft()[1]
        target = 0.0 if abs(self._held) < self.deadband else self._held
        dt = 0.0 if self._last is None else max(t - self._last, 0.0)
        self._last = t
        if self.tau <= 0:
            self._out = target
        else:
            self._out += (target - self._out) * (1.0 - math.exp(-dt / self.tau))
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
