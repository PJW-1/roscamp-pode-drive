# ---- 상태 기계 내부 goal 기록 자료형 ----
from __future__ import annotations

import math
from collections.abc import Hashable
from dataclasses import dataclass, field

from pode_fsm.geometry import Polyline, Pose


# ---- 경로 이동 goal 기록(Move) ----
@dataclass
class Move:
    goal_id: Hashable
    target_id: str
    target: Pose
    route: Polyline
    s: float = 0.0
    s_start: float = 0.0
    final_goal: bool = True
    seq: int = 0
    sent: Polyline | None = None
    sent_from: float = 0.0
    sent_lead: float = 0.0
    nav_running: bool = False
    last_send: float = 0.0
    far_successes: int = 0
    waiting_since: float | None = None
    blocked_since: float | None = None
    handover_since: float | None = None
    free_heading: bool = False
    resends: int = 0  # 피드백이 없어 다시 보낸 수
    ahead_stopped: bool = False  # 앞길이 막혀 스스로 취소함(그 취소 결과는 버린다)
    # 회전 안전: 진행 중 옮기기(TurnFix), 이 다리에서 옮긴 수, 보낸 경로의 회전 자리, 꺾임 뒤 진행 위치 하한
    fix: object | None = None
    fixes: int = 0
    sites: list = field(default_factory=list)
    s_floor: float = -math.inf
    guard_notes: set = field(default_factory=set)  # 회전 안전 한 번만 남기는 기록(no_costmap)
    fix_seen: list = field(default_factory=list)  # 옮기기 기억(켰을 때): 실제로 옮기기를 시작한 자세들
    fix_tries: list = field(default_factory=list)  # 옮기기 기억: [시작 자세, 옮겨 갈 자세, 실패] 목록
    fix_looped: bool = False  # 옮기기 기억: 맴돎으로 섰음(이 다리는 더 옮기지 않는다)


# ---- 복구 진행 기록과 도킹 goal 기록 ----
@dataclass
class Recovery:
    stuck_s: float
    backup_seq: int | None = None
    backup_since: float = 0.0
    follow_since: float = 0.0
    local: bool = False
    wait_until: float | None = None
    stood_since: float = 0.0
    backup_m: float = 0.0


@dataclass
class Dock:
    goal_id: Hashable
    dock_id: str
