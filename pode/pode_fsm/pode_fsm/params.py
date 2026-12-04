# ---- 상태 기계 설정값 정의 ----
from __future__ import annotations

from dataclasses import dataclass

COMM_LOSS_POLICIES = ("stop", "base_end")


# ---- 주행, 막힘, 후진, 복구, 양보 설정 기본값 ----
@dataclass(frozen=True)
class FsmParams:
    arrival_tolerance_m: float = 0.15
    connect_tolerance_m: float = 0.15
    refresh_within_m: float = 0.15
    refresh_every_s: float = 0.5
    heartbeat_timeout_s: float = 1.5
    comm_loss_policy: str = "stop"
    stopped_speed_mps: float = 0.02
    stopped_turn_rps: float = 0.1
    block_report_s: float = 1.0
    block_clear_s: float = 1.0
    unblock_m: float = 0.15  # 막힌 자리에서 이만큼 벗어나야 BLOCKED 해제(추정)
    unblock_clear_s: float = 3.0  # 경로 모드: 물체가 이만큼 계속 안 보여도 해제(추정)
    block_lookahead_m: float = 0.5
    block_timeout_s: float = 90.0
    block_sample_m: float = 0.02
    path_step_m: float = 0.05
    turn_radius_m: float = 0.10
    join_min_off_m: float = 0.02
    join_slope: float = 3.0
    far_success_limit: int = 3
    track_back_m: float = 0.2
    track_ahead_m: float = 1.0
    recovery_attempts: int = 2
    backup_max_m: float = 0.15
    release_distance_m: float = 0.2
    backup_margin_m: float = 0.03
    backup_min_m: float = 0.02
    backup_lateral_limit_m: float = 0.03
    backup_speed_mps: float = 0.08
    backup_time_allowance_s: float = 5.0
    retreat_stop_wait_s: float = 3.0
    reverse_speed_mps: float = 0.05
    backup_result_grace_s: float = 2.0
    nav_result_grace_s: float = 2.0
    recovery_pass_m: float = 0.05
    recovery_timeout_s: float = 10.0
    recovery_reset_m: float = 0.3
    horizon_decel_mps2: float = 0.25
    horizon_min_mps: float = 0.05
    horizon_cap_mps: float = 0.12
    horizon_latency_s: float = 0.3
    blocked_after_s: float = 10.0
    nav_progress_m: float = 0.05
    nav_turn_progress_rad: float = 0.2
    nav_turn_window_s: float = 4.0
    nav_turn_one_way: bool = True  # 한쪽으로 꾸준히 돈 회전만 진행(반 바퀴까지). False면 예전 규칙
    nav_turn_one_way_step_rad: float = 0.05
    local_yield: bool = True
    local_wait_s: float = 2.0
    local_backup_m: float = 0.10
    local_peer_near_m: float = 0.20
    peers_timeout_s: float = 3.0
    follow_lost_detect_s: float = 1.0  # 수락 뒤 피드백 · 결과 없이 이만큼이면 H2 기록(0이면 감지 끔)
    follow_watch_s: float = 0.0  # 수락 뒤 피드백 · 결과 없이 이만큼이면 다시 보냄(0이면 끔)
    follow_resend_max: int = 2  # 한 목표에 다시 보내기 상한
    # 켜면 follow_path 막힘 판정에 실제 발자국(치명 칸)을 더한다.
    # 지금 판정 OR 발자국이라 막힘은 늘기만 한다
    block_footprint: bool = False
    block_footprint_margin_m: float = 0.0  # 발자국 둘레 여유(0 이상)

    # ---- 통신 끊김 정책, 발자국 여유 값 검사 ----
    def __post_init__(self):
        if self.comm_loss_policy not in COMM_LOSS_POLICIES:
            raise ValueError(f"comm_loss_policy must be one of {COMM_LOSS_POLICIES}, "
                             f"got {self.comm_loss_policy!r}")
        if not self.block_footprint_margin_m >= 0.0:
            raise ValueError(f"block_footprint_margin_m must be 0 or more, "
                             f"got {self.block_footprint_margin_m!r}")
