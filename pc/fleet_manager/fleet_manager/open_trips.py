"""재시작 복구 목록 부르기: Hello 뒤 받은 epoch로 /bridge/list_open_trips를 부른다 (RQ-F1 2 · 3번, ROS 없음).

- 한 번에 요청 하나. 답을 reply_limit_s(3초) 안에 못 받거나 accepted=false면 실패로 보고
  1 → 2 → 4 → 8 → 10초(±20%) 뒤 다시 부른다. 성공(빈 목록 포함)하면 끝(켜질 때 한 번).
- 다시 부른 뒤 온 이전 요청의 답은 버린다(STALE).
- 자동 Hello는 하지 않는다(F-11). 세대 번호 불일치도 같은 간격으로 다시 부르기만 한다.

시각은 부르는 쪽이 준 now를 쓴다. 노드는 코어 콜백 그룹 한 스레드에서만 다룬다.
"""
from __future__ import annotations

import random

from fleet_manager.goal_tracker import _factor

DONE, RETRY, STALE = "done", "retry", "stale"


class OpenTripsCall:
    def __init__(self, first_s: float, max_s: float, reply_limit_s: float, rand=random.random):
        self._first_s = first_s
        self._max_s = max_s
        self._reply_limit_s = reply_limit_s
        self._rand = rand
        self._next_key = 0
        self._key: int | None = None  # 답을 기다리는 요청 번호
        self._epochs: dict[int, int] = {}  # 요청 번호 -> 실어 보낸 epoch
        self._sent_at = 0.0
        self._step = 0
        self._next_at = 0.0
        self.done = False

    def due(self, now: float, epoch: int | None, ready: bool) -> int | None:
        """지금 보낼 요청 번호. epoch가 없거나(Hello 전) 서버가 없거나 기다리는 중이면 None."""
        if self.done or epoch is None or not ready or self._key is not None or now < self._next_at:
            return None
        key = self._key = self._next_key
        self._next_key += 1
        self._epochs = {key: epoch}
        self._sent_at = now
        return key

    def epoch_of(self, key: int) -> int:
        return self._epochs[key]

    def expire(self, now: float) -> int | None:
        """한도를 넘긴 요청을 실패로 처리하고 그 번호를 돌려준다(노드가 future를 버린다)."""
        if self._key is None or now - self._sent_at < self._reply_limit_s:
            return None
        key = self._key
        self._fail(now)
        return key

    def answer(self, key: int, now: float, accepted: bool | None) -> str:
        """accepted None은 답 없음 · 예외. DONE · RETRY, 지금 요청이 아니면 STALE."""
        if self.done or key != self._key:
            return STALE
        if now - self._sent_at >= self._reply_limit_s:
            self._fail(now)  # 한도를 넘겨 온 답: 만료 검사보다 먼저 꺼내져도 쓰지 않는다
            return STALE
        if accepted:
            self._key = None
            self.done = True
            return DONE
        self._fail(now)
        return RETRY

    def refused(self, now: float) -> None:
        """받은 목록을 코어가 거절함: 끝을 되돌리고 실패처럼 다시 부른다."""
        self.done = False
        self._fail(now)

    def _fail(self, now: float) -> None:
        interval = min(self._first_s * 2 ** self._step, self._max_s)
        self._key = None
        self._next_at = now + interval * _factor(self._rand)
        if interval < self._max_s:
            self._step += 1  # 상한에 닿으면 더 키우지 않는다(오래 실패해도 넘치지 않게)
