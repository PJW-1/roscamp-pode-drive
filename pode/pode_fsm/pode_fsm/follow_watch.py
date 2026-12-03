# ---- FollowPath 명령 유실(H1 · H2) 감지, ROS 없이 시각만 받는다 ----
from __future__ import annotations

import math

H1, H2 = "H1", "H2"
H1_WINDOW_S = 0.5  # 취소 뒤 이 안에 다음 goal이 피드백 없이 ABORTED면 H1
DETAIL_S = 3.0  # RobotState.detail에 사유 코드를 싣는 시간


def lost_log(kind: str, seq: int) -> str:
    return f"FOLLOW_LOST_{kind} seq={seq}"


def lost_detail(kind: str, seq: int) -> str:
    return f"NAV_CMD_LOST {kind} seq={seq}"


# ---- seq별 수락 · 피드백 · 결과와 마지막 취소 시각 ----
class FollowWatch:
    """detect_s: H2 감지(0이면 H1 · H2 감지 끔). watch_s: 다시 보낼 때(0이면 끔)."""

    def __init__(self, detect_s: float, watch_s: float = 0.0):
        self._detect_s = float(detect_s)
        self._watch_s = float(watch_s)
        # 수락됐고 피드백 · 결과 없음: seq → [수락 시각, H2 알림, 다시 보냄]
        self._accepted: dict[int, list] = {}
        self._fed: set[int] = set()
        self._cancel_at = -math.inf
        self._after_cancel: int | None = None  # 취소 뒤 처음 보낸 seq
        self._cancel_pending = False

    # ---- 노드가 보낸 명령 ----
    def sent(self, seq: int) -> None:
        if self._cancel_pending:
            self._after_cancel, self._cancel_pending = seq, False

    def canceled(self, now: float) -> None:
        self._cancel_at, self._after_cancel, self._cancel_pending = now, None, True

    # ---- 액션 알림 ----
    def accepted(self, seq: int, now: float) -> None:
        if seq not in self._fed:
            self._accepted[seq] = [now, False, False]

    def feedback(self, seq: int) -> None:
        self._fed.add(seq)
        self._accepted.pop(seq, None)

    def result(self, seq: int, outcome: str, now: float, lost: bool = False) -> str:
        # H1이면 H1, 아니면 ""
        fed = seq in self._fed
        self._accepted.pop(seq, None)
        self._fed.discard(seq)
        if (self._detect_s > 0 and not lost and not fed and outcome == "aborted"
                and seq == self._after_cancel and now - self._cancel_at <= H1_WINDOW_S):
            return H1
        return ""

    # ---- 주기 확인: (H2로 알릴 seq, 다시 보낼 seq) ----
    def due(self, now: float) -> tuple[list[int], list[int]]:
        lost, stale = [], []
        for seq, mark in list(self._accepted.items()):
            age = now - mark[0]
            if self._detect_s > 0 and not mark[1] and age >= self._detect_s:
                mark[1] = True
                lost.append(seq)
            if self._watch_s > 0 and not mark[2] and age >= self._watch_s:
                mark[2] = True
                stale.append(seq)
            if (mark[1] or self._detect_s <= 0) and (mark[2] or self._watch_s <= 0):
                del self._accepted[seq]
        return lost, stale
