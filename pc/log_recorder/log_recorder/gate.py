"""거르기: 상태 토픽은 값이 바뀔 때와 1초마다, /rosout은 수준으로. ROS 없이 동작한다."""
import json
import threading

STATE_PERIOD_S = 1.0


def _strip_stamp(value):
    if isinstance(value, dict):
        return {k: _strip_stamp(v) for k, v in value.items() if k != "stamp"}
    if isinstance(value, list):
        return [_strip_stamp(v) for v in value]
    return value


def fingerprint(data: dict) -> str:
    """깊이와 상관없이 "stamp" 키를 뺀 뒤 정렬된 JSON 문자열로 만든다."""
    return json.dumps(_strip_stamp(data), sort_keys=True, default=str)


class StateGate:
    """토픽별로 마지막 저장한 값과 시각을 기억한다. 저장하면 True."""

    def __init__(self, period_s: float = STATE_PERIOD_S):
        self._period_s = period_s
        self._last: dict[str, tuple[str, float]] = {}
        self._lock = threading.Lock()

    def admit(self, topic: str, data: dict, now_s: float) -> bool:
        fp = fingerprint(data)
        with self._lock:
            prev = self._last.get(topic)
            if prev is not None and prev[0] == fp and now_s - prev[1] < self._period_s:
                return False
            self._last[topic] = (fp, now_s)
            return True


def level_admit(data: dict, min_level: int) -> bool:
    return data["level"] >= min_level
