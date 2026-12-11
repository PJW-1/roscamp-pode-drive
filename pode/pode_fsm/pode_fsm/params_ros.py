# ---- ROS 파라미터로 상태 기계 설정값 선언과 읽기 ----
from __future__ import annotations

from pode_fsm.order_fsm import OrderParams
from pode_fsm.params import FsmParams

# ---- ROS 파라미터 이름 목록 ----
_FLOAT_PARAMS = (
    "arrival_tolerance_m", "connect_tolerance_m", "refresh_within_m", "refresh_every_s",
    "heartbeat_timeout_s", "stopped_speed_mps", "stopped_turn_rps", "block_report_s",
    "block_clear_s", "unblock_m", "unblock_clear_s", "block_timeout_s", "block_lookahead_m",
    "path_step_m", "turn_radius_m",
    "join_min_off_m", "join_slope",
    "backup_max_m", "release_distance_m", "backup_margin_m", "backup_min_m",
    "backup_lateral_limit_m", "backup_speed_mps", "backup_time_allowance_s",
    "backup_result_grace_s", "recovery_pass_m", "recovery_timeout_s", "recovery_reset_m",
    "retreat_stop_wait_s", "reverse_speed_mps", "nav_result_grace_s",
    "horizon_decel_mps2", "horizon_min_mps", "horizon_cap_mps", "horizon_latency_s",
    "blocked_after_s", "nav_progress_m", "nav_turn_progress_rad", "nav_turn_window_s",
    "nav_turn_one_way_step_rad",
    "local_wait_s", "local_backup_m", "local_peer_near_m", "peers_timeout_s",
    "follow_lost_detect_s", "follow_watch_s", "ahead_stop_m", "ahead_margin_m",
    "rotate_guard_margin_m", "rotate_guard_extra_rad", "rotate_guard_min_rad",
    "rotate_guard_nav_min_rad", "rotate_guard_goal_yaw_rad", "rotate_guard_lookahead_min_m",
    "rotate_guard_lookahead_max_m", "rotate_guard_look_m", "rotate_guard_step_m",
    "rotate_guard_shift_max_m", "rotate_guard_aim_rad",
    "rotate_guard_swept_clear_m", "rotate_guard_swept_step_rad", "rotate_guard_swept_jitter_rad",
    "rotate_guard_body_length_m", "rotate_guard_body_width_m", "rotate_guard_body_x_m",
    "rotate_guard_memory_xy_m", "rotate_guard_memory_yaw_rad")
_INT_PARAMS = ("recovery_attempts", "follow_resend_max", "rotate_guard_max_fixes")
_ORDER_PARAMS = ("join_m", "pass_m")


# ---- 파라미터 선언 후 FsmParams와 OrderParams 만들기 ----
def declare_fsm_params(node) -> tuple[FsmParams, OrderParams]:
    d = FsmParams()
    declare = node.declare_parameter
    o = OrderParams()
    for name in _ORDER_PARAMS:
        declare(f"order_{name}", float(getattr(o, name)))
    for name in _FLOAT_PARAMS:
        declare(name, float(getattr(d, name)))
    for name in _INT_PARAMS:
        declare(name, int(getattr(d, name)))
    declare("comm_loss_policy", d.comm_loss_policy)
    declare("local_yield", d.local_yield)
    declare("nav_turn_one_way", d.nav_turn_one_way)
    declare("ahead_stop", d.ahead_stop)
    declare("ahead_stop_prefix", d.ahead_stop_prefix)
    declare("ahead_footprint", d.ahead_footprint)
    declare("ahead_all_legs", d.ahead_all_legs)
    declare("rotate_guard", d.rotate_guard)
    declare("rotate_guard_swept", d.rotate_guard_swept)
    declare("rotate_guard_fix_memory", d.rotate_guard_fix_memory)
    declare("guard_skip_ids", d.guard_skip_ids)
    declare("footprint_xy", [float(v) for xy in d.footprint for v in xy])  # x0, y0, x1, y1, ...
    get = node.get_parameter
    xy = [float(v) for v in get("footprint_xy").value]
    if len(xy) % 2:
        raise ValueError(f"footprint_xy needs x, y pairs, got {len(xy)} values")
    return (
        FsmParams(**{name: float(get(name).value) for name in _FLOAT_PARAMS},
                  **{name: int(get(name).value) for name in _INT_PARAMS},
                  comm_loss_policy=str(get("comm_loss_policy").value),
                  local_yield=bool(get("local_yield").value),
                  nav_turn_one_way=bool(get("nav_turn_one_way").value),
                  ahead_stop=bool(get("ahead_stop").value),
                  ahead_stop_prefix=str(get("ahead_stop_prefix").value),
                  ahead_footprint=bool(get("ahead_footprint").value),
                  ahead_all_legs=bool(get("ahead_all_legs").value),
                  rotate_guard=bool(get("rotate_guard").value),
                  rotate_guard_swept=bool(get("rotate_guard_swept").value),
                  rotate_guard_fix_memory=bool(get("rotate_guard_fix_memory").value),
                  guard_skip_ids=str(get("guard_skip_ids").value),
                  footprint=tuple(zip(xy[::2], xy[1::2], strict=True))),
        OrderParams(**{name: float(get(f"order_{name}").value) for name in _ORDER_PARAMS}),
    )
