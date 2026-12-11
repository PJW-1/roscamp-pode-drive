# ---- 상태 기계 설정값 정의 ----
from __future__ import annotations

import math
from dataclasses import dataclass

COMM_LOSS_POLICIES = ("stop", "base_end")
# 로봇 몸 다각형(base_link 기준, m)
FOOTPRINT = ((0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
             (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
             (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021))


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
    # 청소 줄(ahead_stop_prefix로 시작하는 목표)을 달리는 중에도 앞길 costmap을 보고 막히면 서서 BLOCKED(기본 끔)
    ahead_stop: bool = False
    ahead_stop_m: float = 0.15  # 로봇 위치에서 경로를 따라 이만큼 안의 점이 막히면 선다
    ahead_stop_prefix: str = "clean_line_"
    # 앞길 정지와 풀림을 몸 모양으로 본다: 경로 표본 자세의 넓힌 발자국 안에 LETHAL 칸이 있으면 막힘(기본 끔)
    ahead_footprint: bool = False
    ahead_margin_m: float = 0.005  # 발자국을 바깥으로 이만큼 넓힌다
    footprint: tuple[tuple[float, float], ...] = FOOTPRINT
    # 모든 다리 앞길 검사(기본 끔): ahead_stop · ahead_footprint와 함께 켜면 접두어와 상관없이
    # guard_skip_ids에 없는 모든 고정 경로 · Nav2 goal 다리에 앞길 정지를 건다(접두어 규칙은 그대로)
    ahead_all_legs: bool = False
    # 회전 안전(기본 끔): 제자리로 돌 자리에서 몸이 쓸고 지나갈 영역을 로컬 costmap으로 보고,
    # 막혔으면 들어온 방향을 따라 뒤(먼저) · 앞으로 곧게 옮긴 뒤 돈다. 자리가 없으면 서서 BLOCKED
    rotate_guard: bool = False
    rotate_guard_margin_m: float = 0.005  # 위치 · 라이다 오차 여유
    rotate_guard_extra_rad: float = 0.15  # 도는 구간 양 끝을 넓히는 각(넘침 · 흔들림)
    rotate_guard_min_rad: float = 0.70  # 고정 경로 RPP rotate_to_heading_min_angle
    rotate_guard_nav_min_rad: float = 0.25  # Nav2 goal(FollowPathGoal, avoidance.yaml)
    rotate_guard_goal_yaw_rad: float = 0.12  # general_goal_checker yaw
    rotate_guard_lookahead_min_m: float = 0.10  # RPP 앞보기 범위 두 끝
    rotate_guard_lookahead_max_m: float = 0.25
    rotate_guard_look_m: float = 0.30  # 앞 회전 자리를 다시 보는 거리
    rotate_guard_step_m: float = 0.005  # 옮길 자리 찾기 간격
    rotate_guard_shift_max_m: float = 0.20  # 옮길 자리 찾기 상한(앞뒤 각각)
    rotate_guard_max_fixes: int = 3  # 한 다리에서 옮기기 상한(종류와 상관없이, 넘으면 서서 BLOCKED)
    # 옮기는 길(GO)의 곧은 조각 방향이 몸 방향과 이보다 크게 다르면 먼저 제자리에서 돈다. RPP는
    # rotate_to_heading_min_angle(0.70) 아래에서는 돌며 나아가 호를 그린다(12-10 cartq_new_1: 0.96 rad 차이로
    # 길보다 4 cm 카트 쪽으로 붙어 닿음, cartq_new_4: 약 0.2 rad라 0.20 문턱에서 돌지 않았다고 봄 [추측]).
    # 12-11: 0.20에서 목표 확인 yaw(0.12)로 내림. 이보다 작은 차이는 한 자세 경로를 보내도 돌지 않고 성공한다
    rotate_guard_aim_rad: float = 0.12
    # 12-11 19시 사용자 결정(기본 끔, 3회차 칸에서만 켬). 아이디어 출처: 팀원 회피 코드 sensor_fusion_space_avoid v5.6.3
    # (1) 직사각형 몸 쓸기 검사: 모든 제자리 회전(AIM 포함)에서 기존 검사에 더해, 도는 방향 기준 -2°부터 목표 +2°까지
    # 2° 이하 간격 자세마다 직사각형 몸과 칸 사이 부호 있는 거리가 여유 이상이어야 돈다(path_metrics · rotation_clear)
    rotate_guard_swept: bool = False
    rotate_guard_swept_clear_m: float = 0.03  # 라이다 근거리 실측에서 1 cm 틈이 2.9 cm로 읽힘
    rotate_guard_swept_step_rad: float = math.radians(2.0)
    rotate_guard_swept_jitter_rad: float = math.radians(2.0)  # checked_candidate: 각을 흔들어도 안전해야
    rotate_guard_body_length_m: float = 0.12
    rotate_guard_body_width_m: float = 0.112
    rotate_guard_body_x_m: float = -0.018  # 몸 직사각형 가운데의 x(회전 중심 base_footprint 기준, FOOTPRINT x 범위 가운데)
    # (2) 실패한 옮기기 기억(failed_turns · failed_paths · [LOOP DETECTED]): 다리마다 비운다
    rotate_guard_fix_memory: bool = False
    rotate_guard_memory_xy_m: float = 0.025
    rotate_guard_memory_yaw_rad: float = math.radians(10.0)
    guard_skip_ids: str = "W O P-1 P-2 P-3"  # 회전 안전과 넓힌 앞길 검사를 끄는 목표(일부러 붙는 다리)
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

    # ---- 통신 끊김 정책 값 검사 ----
    def __post_init__(self):
        if self.comm_loss_policy not in COMM_LOSS_POLICIES:
            raise ValueError(f"comm_loss_policy must be one of {COMM_LOSS_POLICIES}, "
                             f"got {self.comm_loss_policy!r}")
        if len(self.footprint) < 3:
            raise ValueError(f"footprint needs at least 3 points, got {len(self.footprint)}")
