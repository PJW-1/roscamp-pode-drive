# ---- Nav2 lifecycle이 active인지 묻기(lifecycle_manager의 is_active) ----
from __future__ import annotations


class ActiveCheck:
    """configure만 끝난 Nav2 서버는 보이지만 goal을 거절한다. 그래서 active인지도 묻는다.
    콜백 안에서 기다리지 않는다: 물음은 한 번에 하나, period_s마다 많아야 하나 보내고
    답은 다음 poll에서 읽는다. period_s 안에 답이 없으면 버리고 다시 묻는다."""

    def __init__(self, client, request, period_s: float = 0.5):
        self._client = client
        self._request = request
        self._period = period_s
        self._future = None
        self._sent: float | None = None

    def poll(self, now: float) -> bool:
        future = self._future
        if future is not None and future.done():
            self._future = None
            try:
                answer = future.result()
            except Exception:  # noqa: BLE001 - 답을 못 받았으면 아직 active가 아니라고 본다
                answer = None
            if answer is not None and answer.success:
                return True
        if self._sent is not None and now - self._sent < self._period:
            return False
        if self._future is not None:
            self._client.remove_pending_request(self._future)
            self._future = None
        if not self._client.service_is_ready():
            return False
        self._future = self._client.call_async(self._request)
        self._sent = now
        return False
