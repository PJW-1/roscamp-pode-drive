# ---- 운영 파라미터 정의와 파일에서 읽기 ----
from __future__ import annotations

import math
from dataclasses import dataclass, field, fields
from pathlib import Path

import yaml

DEFAULT_PARAMS = Path(__file__).parents[1] / "data" / "fleet_params.yaml"
COMM_LOSS_POLICIES = ("stop", "base_end")
# 청소 로봇 겹침 검사 대상: 전부, 가까운 앞쪽만, 끔
CLEAN_CHECK_MODES = ("all", "ahead", "off")
# yaml에 없어도 되는 키(zone_clear_m 0이면 footprint_radius_m + release_margin_m)
OPTIONAL = frozenset({"zone_clear_m", "clean_edge_every", "clean_max_laps",
                       "clean_wait_run_mode", "clean_wait_first_order",
                       "clean_band_from_plan", "clean_plan_max_age_s", "clean_plan_off_m",
                       "skip_cancel_before_move", "eta_from_plan",
                       "queue_spot_wait", "queue_spot_soon_s", "queue_spot_wait_max_s",
                       "swap_timeout_by_arm", "report_retry_max_s",
                       "clean_box_skip", "clean_box_clear_m", "clean_keep_line",
                       "clean_deadlock_s", "clean_box_nav", "clean_box_nav_s",
                       "clean_box_stuck_max", "clean_box_retry", "clean_box_rejoin",
                       "clean_box_rejoin_moves", "clean_box_nav_quit",
                       "clean_swept_skip_after"})
# 0이 '끔'인 키. 다른 시간·거리 키는 0보다 커야 한다
ZERO_MEANS_OFF = frozenset({"zone_clear_m", "idle_watch_s", "silent_limit_s", "start_limit_s",
                            "battery_low_pct", "nav_pass_m", "nav_turn_rps"})
# 값의 단위를 나타내는 키 끝말
MEASURE_SUFFIXES = ("_s", "_m", "_mps", "_rps", "_pct", "_deg")
# Pode 기본 blocked_after_s(계약에 없어 값을 따로 적는다)
ROBOT_BLOCKED_AFTER_S = 10.0
# 상태 보고 주기와 두 쪽 진전 측정 차이에 대한 여유
BLOCKED_REPORT_MARGIN_S = 2.0
# IR-41: 보고·취소를 다시 보낼 때 간격을 ±20% 무작위로 늘이고 줄인다
RETRY_JITTER = 0.2
# IR-40 표: Report* 응답 한도. 이보다 오래 답이 없는 요청만 클라이언트가 버린다(IR-41)
REPORT_REPLY_LIMIT_S = 3.0


# ---- FleetParams: 운영 파라미터 목록 ----
@dataclass(frozen=True)
class FleetParams:
    basket_capacity: int
    robot_radius_m: float
    release_margin_extra_m: float
    release_distance_m: float
    release_confirm_samples: int
    lane_error_warn_m: float
    move_retry_limit: int
    move_retry_wait_s: float
    arrival_tolerance_m: float
    arrival_settle_s: float
    startup_wait_s: float
    comm_timeout_s: float
    heartbeat_period_s: float
    heartbeat_timeout_s: float
    recover_check_s: float
    arm_cancel_wait_s: float
    robot_timeout_settle_s: float
    arm_retry_wait_s: float
    fill_timeout_s: float
    swap_timeout_s: float
    cancel_retry_s: float
    cancel_warn_after: int
    report_retry_s: float
    zone_wait_warn_s: float
    deadlock_grace_s: float
    score_same_call: float
    score_distance_weight: float
    priority_at_station: int
    priority_has_cargo: int
    input_pose_margin_m: float = 1.0
    stall_s: float = 12.0
    stall_move_m: float = 0.05
    dock_stall_s: float = 130.0
    blocked_mark_s: float = 10.0
    blocked_timeout_s: float = 60.0
    blocked_reset_m: float = 0.30
    blocked_reset_s: float = 20.0
    idle_watch_s: float = 0.0  # 기록 호환 기본값(파일 값은 따로)
    battery_low_pct: float = 0.0
    battery_charged_pct: float = 80.0
    dispatch_retry_wait_s: float = 2.0
    dispatch_retry_limit: int = 3
    self_recovery_limit_s: float = 45.0
    traffic_mode: str = "zones"
    nav_speed_mps: float = 0.12
    nav_eta_speed_ratio: float = 1.0  # 기록 호환 기본값
    follow_speed_mps: float = 0.12
    retreat_speed_mps: float = 0.05
    nav_pass_m: float = 0.0  # 기록 호환 기본값
    nav_turn_rps: float = 0.0  # 기록 호환 기본값
    nav_goal_tolerance_m: float = 0.05
    footprint_radius_m: float = 0.085
    release_margin_m: float = 0.05
    zone_clear_m: float = 0.0
    node_clear_m: float = 0.20
    lane_follow_gap_s: float = 4.0
    lane_hysteresis_s: float = 5.0
    lane_handover_s: float = 30.0
    dock_wait_estimate_s: float = 30.0
    blocked_retry_s: float = 60.0
    near_m: float = 0.30
    near_stuck_s: float = 5.0
    outside_zone_m: float = 0.05
    outside_zone_samples: int = 5
    pose_jump_window_s: float = 2.0
    pose_jump_m: float = 0.15
    pose_jump_quiet_s: float = 5.0
    redock_wait_s: float = 10.0
    lost_dock_reach_m: float = 0.15
    lost_dock_yaw_deg: float = 15.0
    retreat_clear_m: float = 0.20
    use_order_model: bool = True
    lookahead_s: float = 2.0
    standby_lookahead_s: float = 0.5
    comm_base_hold_extra_s: float = 3.0
    comm_loss_policy: str = "stop"
    silent_limit_s: float = 0.0  # 기록 호환 기본값
    start_limit_s: float = 0.0  # 기록 호환 기본값
    blocked_by_position: bool = True
    obstacle_look_m: float = 0.30
    check_range_m: float = 0.6
    check_radius_m: float = 0.10
    check_interval_s: float = 5.0
    clear_confirm: int = 2
    blocked_retry_max_s: float = 300.0
    plan_split: bool = False  # 해결안 B: 지도 splits대로 Nav2 goal을 둘로 나눈다. 기록 호환: 끔
    report_max_in_flight: int = 4
    report_retry_max_s: float = 10.0
    clean_reach_m: float = 0.18
    clean_blocked_s: float = 2.0
    clean_retry_s: float = 5.0
    clean_defer_limit: int = 3
    clean_detour_margin_m: float = 0.20
    clean_block_look_m: float = 0.5
    clean_conflict_reach_m: float = 0.18
    clean_hold_check: str = "all"
    clean_base_check: str = "all"
    clean_conflict_ahead_m: float = 1.0
    clean_yield_band_m: float = 0.30
    clean_yield_margin_m: float = 0.05
    # 운반 로봇이 보고한 실제 Nav2 경로로 띠를 그린다
    clean_band_from_plan: bool = True
    clean_plan_max_age_s: float = 60.0
    clean_plan_off_m: float = 0.15
    clean_yield_near_m: float = 0.30
    clean_yield_wait_s: float = 10.0
    clean_stuck_s: float = 5.0
    clean_wait_max_s: float = 20.0
    clean_wait_check_s: float = 1.0
    clean_backup_max_m: float = 0.30
    clean_tuck_rows: int = 3
    clean_tuck_clear_m: float = 0.03
    clean_tuck_wait_s: float = 30.0
    clean_tuck_lane_m: float = 0.30
    clean_edge_every: int = 0  # 이 바퀴 수마다 줄 뒤 가장자리 한 바퀴(계획 6-1). 0이면 끔(기본, 키 없는 옛 파일도)
    # 이만큼 바퀴를 마치면 집에 선다(0이면 끝없이)
    clean_max_laps: int = 0
    # 켜면 첫 운영 상태(주문 보드)를 받기 전에는 바퀴를 시작하지 않는다
    clean_wait_run_mode: bool = False
    # 켜면 주문판에 첫 주문이 보이기 전에는 바퀴를 시작하지 않는다
    clean_wait_first_order: bool = False
    # 규칙 1(상자): 켜면 막힌 줄은 다시 시도하지 않고 남은 부분을 못 닦음으로 적는다. 기본 끔
    clean_box_skip: bool = False
    clean_box_clear_m: float = 0.076  # 상자 몸 틈(몸 반폭 + 여유). 이 안이면 똑바로 물러나고, 길은 이 밖으로 짠다
    # 규칙 1에서 막힌 뒤 다음 줄 시작점까지는 Nav2 goal로 간다(실시간 costmap). 기본 끔
    clean_box_nav: bool = False
    clean_box_nav_s: float = 60.0  # 그 Nav2 goal 시간 상한. 넘으면 거두고 그 줄을 못 닦음으로 적는다
    # 상자 몸 틈에서 못 물러남(CLEAN_STUCK)을 이만큼 되풀이하면 그 틈은 그만 물러나고,
    # 막힌 다리의 줄이 남았으면 그 줄만 못 닦음으로 넘긴다. 0이면 상한 없음
    clean_box_stuck_max: int = 0
    # 같은 청소 다리(나가기 · 집으로 가는 Nav2 다리)에서 로봇이 회전 쓸기 검사로 선 BLOCKED(detail ROTATE_SWEPT)가
    # 이만큼 이어지면 그 다리를 건너뛰고 다음 다리로 간다(CLEAN_LEG_SKIP, 사용자 결정 12-12). 0이면 끔(기본, 키 없는 옛 파일도)
    clean_swept_skip_after: int = 0
    # 시작점 전에 막힌 줄(Nav2 다리 실패, 줄 앞에서 막힘)은 바퀴 끝에 가까운 것부터 Nav2 goal로 한 번 더 간다. 기본 끔
    clean_box_retry: bool = False
    # 시작점 Nav2 다리가 BLOCKED로 서면 그 멈춤에서는 상자 몸 틈에서 물러나지 않고 그 다리를 버린다(줄은 바퀴 끝 재시도로,
    # 줄 복귀 다리는 줄 복귀 옮김이 먼저). clean_box_nav · clean_box_retry도 켜야 함. 기본 끔
    clean_box_nav_quit: bool = False
    # 줄 위에서 막히면 같은 줄의 상자 너머 지점을 로봇 costmap(CheckClear)으로 골라 Nav2 goal로 가서 남은 줄을 잇는다
    # (clean_box_nav도 켜야 함). 기본 끔
    clean_box_rejoin: bool = False
    clean_box_rejoin_moves: int = 2  # 너머 지점 Nav2 goal이 막히면 줄을 따라 더 앞 지점으로 옮기는 횟수
    # 규칙 2(좁은 곳): 켜면 비킬 자리가 없어도 집으로 가지 않고 지금 줄을 잇거나 선다. 기본 끔
    clean_keep_line: bool = False
    clean_deadlock_s: float = 20.0  # 규칙 2 교착 감시: 만난 채 둘 다 이만큼 서 있으면 집으로 간다
    # IR-40 표: 브리지 Report*·Hello 응답 한도와 재전송 간격(1 → 2 → 4 s, 상한), 동시 요청 상한
    bridge_reply_limit_s: float = 3.0
    bridge_retry_first_s: float = 1.0
    bridge_retry_max_s: float = 10.0
    bridge_max_in_flight: int = 4
    # 켜면 같은 tick에 새 이동이 바로 이어질 때 그 앞 이동 취소를 보내지 않는다(명령 유실 H1 · H2)
    skip_cancel_before_move: bool = False
    # 켜면 ETA의 nav_goal 첫 조각 남은 거리를 보고받은 경로(move_plan) 길이로 잰다. 기본 켬
    eta_from_plan: bool = True
    # 켜면 출고 같은 줄 아닌 스테이션의 가장 싼 대기 자리를 지나가는 로봇이 곧 비우면
    # 선 자리에서 기다린다(spot_wait.py). 기본 끔
    queue_spot_wait: bool = False
    queue_spot_soon_s: float = 10.0  # 지나가는 로봇이 그 자리에 닿을 ETA가 이 안이면 "곧 비워짐"
    queue_spot_wait_max_s: float = 20.0  # 이만큼 기다려도 안 비면 지금 규칙(다른 자리, 주차)으로
    # 팔 서버 이름(arm_ship) -> swap 제한 시간(s). 없는 팔은 swap_timeout_s. 기본은 비어 있다
    swap_timeout_by_arm: dict = field(default_factory=dict)

    # ---- 파라미터 값 검사 ----
    def __post_init__(self):
        if self.comm_loss_policy not in COMM_LOSS_POLICIES:
            raise ValueError(f"comm_loss_policy must be one of {COMM_LOSS_POLICIES}, "
                             f"got {self.comm_loss_policy!r}")
        if isinstance(self.clean_edge_every, int) and self.clean_edge_every < 0:
            raise ValueError(f"clean_edge_every must be 0 (off) or more, got {self.clean_edge_every}")
        if isinstance(self.clean_max_laps, int) and self.clean_max_laps < 0:
            raise ValueError(f"clean_max_laps must be 0 (no end) or more, got {self.clean_max_laps}")
        if isinstance(self.clean_box_rejoin_moves, int) and self.clean_box_rejoin_moves < 0:
            raise ValueError(f"clean_box_rejoin_moves must be 0 or more, got {self.clean_box_rejoin_moves}")
        if isinstance(self.clean_swept_skip_after, int) and self.clean_swept_skip_after < 0:
            raise ValueError("clean_swept_skip_after must be 0 (off) or more, "
                             f"got {self.clean_swept_skip_after}")
        if isinstance(self.clean_box_stuck_max, int) and self.clean_box_stuck_max < 0:
            raise ValueError("clean_box_stuck_max must be 0 (no limit) or more, "
                             f"got {self.clean_box_stuck_max}")
        for name in ("clean_hold_check", "clean_base_check"):
            if getattr(self, name) not in CLEAN_CHECK_MODES:
                raise ValueError(f"{name} must be one of {CLEAN_CHECK_MODES}, "
                                 f"got {getattr(self, name)!r}")
        ratio = self.nav_eta_speed_ratio
        if (isinstance(ratio, bool) or not isinstance(ratio, (int, float))
                or not _finite(ratio) or not 0.0 < ratio <= 1.0):
            raise ValueError(f"nav_eta_speed_ratio must be a number in (0, 1], got {ratio!r}")
        # 너무 작은 속도는 ETA 나누기를 깨므로 막는다
        speed = self.nav_speed_mps
        if isinstance(speed, (int, float)) and speed > 0.0 and not speed * ratio > 0.0:
            raise ValueError(f"nav_eta_speed_ratio {ratio!r} makes the ETA speed zero")


# ---- 파라미터 파일 읽기 ----
def load_params(path=None) -> FleetParams:
    source = Path(path) if path else DEFAULT_PARAMS
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{source}: expected a mapping of parameters")
    names = {f.name for f in fields(FleetParams)}
    missing = sorted(names - OPTIONAL - set(data))
    unknown = sorted(set(data) - names)
    if missing or unknown:
        raise ValueError(f"{source}: missing keys {missing}, unknown keys {unknown}")
    check_types(data, source)
    params = FleetParams(**data)
    check_measures(params, source)
    return params


def _finite(value) -> bool:
    # 실수로 바꿀 수 없는 큰 정수는 유한하지 않은 값으로 본다
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


# ---- 타입 검사: 불리언·문자열은 숫자가 아니고, 실수는 유한 ----
def check_types(data: dict, source="params") -> None:
    for f in fields(FleetParams):
        if f.name not in data:
            continue
        value = data[f.name]
        if f.name == "swap_timeout_by_arm":
            ok = isinstance(value, dict) and all(
                isinstance(k, str) and isinstance(v, (int, float)) and not isinstance(v, bool)
                and _finite(v) and v > 0 for k, v in value.items())
        elif f.type == "bool":
            ok = isinstance(value, bool)
        elif f.type == "str":
            ok = isinstance(value, str)
        elif f.type == "int":
            ok = isinstance(value, int) and not isinstance(value, bool)
        else:
            ok = (isinstance(value, (int, float)) and not isinstance(value, bool)
                  and _finite(value))
        if not ok:
            raise ValueError(f"{source}: {f.name} must be a finite {f.type}, got {value!r}")
    if data.get("release_confirm_samples", 1) < 1:
        raise ValueError(f"{source}: release_confirm_samples must be >= 1, "
                         f"got {data['release_confirm_samples']!r}")
    if data.get("report_max_in_flight", 1) < 1:
        raise ValueError(f"{source}: report_max_in_flight must be >= 1, "
                         f"got {data['report_max_in_flight']!r}")
    if data.get("bridge_max_in_flight", 1) < 1:
        raise ValueError(f"{source}: bridge_max_in_flight must be >= 1, "
                         f"got {data['bridge_max_in_flight']!r}")
    if data.get("bridge_retry_first_s", 0) > data.get("bridge_retry_max_s", math.inf):
        raise ValueError(f"{source}: bridge_retry_first_s must be <= bridge_retry_max_s")
    if data.get("report_retry_max_s", 10.0) < data["report_retry_s"]:
        max_s = data.get("report_retry_max_s", 10.0)
        raise ValueError(f"{source}: report_retry_max_s must be >= report_retry_s, "
                         f"got {max_s!r} < {data['report_retry_s']!r}")


# ---- 시간·거리 값 검사: 유한, 음수 아님, 끔이 아니면 0보다 큼 ----
def check_measures(params: FleetParams, source="params") -> None:
    for name in (f.name for f in fields(FleetParams)):
        if not name.endswith(MEASURE_SUFFIXES):
            continue
        value = getattr(params, name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{source}: {name} must be a number, got {value!r}")
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{source}: {name} must be finite and >= 0, got {value!r}")
        if value == 0 and name not in ZERO_MEANS_OFF:
            raise ValueError(f"{source}: {name} must be > 0 (0 does not mean off), got {value!r}")
        if name.endswith("_pct") and value > 100:
            raise ValueError(f"{source}: {name} must be <= 100, got {value!r}")


# ---- PC·로봇 시간 관계 경고(오류 아님) ----
def timing_warnings(params: FleetParams) -> list[str]:
    # BLOCKED 보고가 멈춤 시계를 세우는 것은 move goal뿐이다(dock_stall_s는 대상 아님)
    need = ROBOT_BLOCKED_AFTER_S + BLOCKED_REPORT_MARGIN_S
    if params.stall_s < need:
        return [f"stall_s {params.stall_s:g} s is shorter than the robot default blocked_after_s "
                f"{ROBOT_BLOCKED_AFTER_S:g} s + {BLOCKED_REPORT_MARGIN_S:g} s = {need:g} s: "
                f"the fleet may take back a goal before the robot reports BLOCKED"]
    return []
