"""fleet 재시작 복구의 목록 부르기 상태 (C-01 RQ-F1 2 · 3 · 5단계, F-1 · F-11). ROS 없음.

- 켜진 뒤 central의 열린 운반 건 목록(list_open_trips)을 받아 올 때까지 다시 부른다.
  3초 안에 답이 없거나 accepted=false면 실패. 실패 간격은 report_queue와 같은 식
  (first_s부터 두 배씩, 상한 max_s, 간격에 goal_tracker._factor 배수).
- 요청을 보내는 순간 가진 가장 최근 주문판의 order_id 집합을 그 요청 번호에 묶는다(F-1).
  목록에 없는 주문판 건은 "끝난 건"으로 판정하는 근거라, 보낸 때의 주문판이어야 한다.
  주문판을 한 번도 못 받았으면 보내지 않는다.
- 다시 보낸 뒤 온 옛 번호의 답은 버린다. 자동 Hello는 하지 않는다(F-11).
- 노드는 due · expire · answer만 부른다(report_queue와 같은 꼴). 요청 전달과
  remove_pending_request는 노드가 한다. 트립 변환은 노드가 adapters로 한다.
- stop() · 다시 부르는 start()는 모드 전환(PR 4)이 같은 길로 쓴다.
"""
import random
from dataclasses import dataclass

from fleet_manager.goal_tracker import _factor


@dataclass(frozen=True)
class ListAsk:
    number: int
    epoch: int


@dataclass(frozen=True)
class Recovered:
    board_ids: frozenset
    trips: tuple


class ListCaller:
    def __init__(self, first_s: float, max_s: float, reply_limit_s: float, rand=random.random):
        self._first_s = first_s
        self._max_s = max_s
        self._limit_s = reply_limit_s
        self._rand = rand
        self._counter = 0       # 번호는 stop · start를 거쳐도 이어 감(옛 답과 겹치지 않게)
        self._reset()

    def _reset(self) -> None:
        self._started = False
        self._epoch = 0
        self._board = None      # 가장 최근 주문판 id (없으면 None)
        self._pending = None    # (번호, 보낸 시각, 묶은 주문판)
        self._next_at = 0.0
        self._step = 0
        self.done = False

    def start(self, epoch: int, now: float) -> None:
        # 새 세대로 처음부터. 기다리던 요청 · 끝남 표시 · 단계를 버린다(주문판은 남김)
        board = self._board
        self._reset()
        self._board = board
        self._started = True
        self._epoch = epoch
        self._next_at = now

    def stop(self):
        # 시작 전 상태로. 기다리던 요청이 있었으면 번호를 돌려줌(노드가 remove_pending_request)
        number = self._pending[0] if self._pending else None
        self._reset()
        return number

    def on_board(self, board_ids) -> None:
        self._board = frozenset(board_ids)

    def due(self, now: float, ready: bool):
        if (not self._started or self.done or self._pending is not None
                or self._board is None or not ready or now < self._next_at):
            return None
        self._counter += 1
        self._pending = (self._counter, now, self._board)
        return ListAsk(self._counter, self._epoch)

    def expire(self, now: float):
        if self._pending is None or now - self._pending[1] < self._limit_s:
            return None
        number = self._pending[0]
        self._fail(now)
        return number

    def answer(self, number: int, now: float, accepted, trips=()):
        if self._pending is None or self._pending[0] != number:
            return None
        board = self._pending[2]
        if accepted:
            self._pending = None
            self.done = True
            return Recovered(board, tuple(trips))
        self._fail(now)
        return None

    def _fail(self, now: float) -> None:
        # report_queue._fail과 같은 식. 간격은 실패 시각부터 셈
        self._pending = None
        interval = min(self._first_s * 2 ** self._step, self._max_s)
        self._next_at = now + interval * _factor(self._rand)
        if self._first_s * 2 ** self._step < self._max_s:   # 상한 뒤엔 단계를 올리지 않음(float 넘침 방지)
            self._step += 1

    def waiting(self, now: float) -> str:
        if not self._started or self.done:
            return ""
        return "board" if self._board is None else "list"


def outside_rest_spot(site, x: float, y: float, tolerance_m: float) -> bool:
    """대기 · 충전 자리(site.parking) 밖이면 True. 가장 가까운 지도 노드가 parking에 있고
    그 거리가 tolerance_m 이하일 때만 안(F-18)."""
    name = site.nearest_node(x, y)
    if name is None or name not in site.parking:
        return True
    node = site.nodes[name]
    return ((node.x - x) ** 2 + (node.y - y) ** 2) ** 0.5 > tolerance_m
