"""청소 로봇 비키기 Gazebo 판(G9b-a, 2026-12-06)의 장면 · 칸 · 판 이름.

run_yield.sh(launch 인자 · 관제 파라미터 사본), end_watch.py(판 끝), yield_metrics.py(지표)가 함께 읽는다.
판 이름은 <장면>_<칸>_<번호>(예: fleet8_baseline_3). 칸 이름에는 밑줄을 쓰지 않는다.

장면
- fleet8: 운반 2(pode1 P-3, pode2 P-2) + 청소 1(pode3 P-1), 주문 8건(sim/fleet_gz_sim/scenarios/gz_v7.yaml).
  운반 로봇이 청소 줄을 가로지르고, 따라가고, 마주 오는 만남이 생긴다. 12-05 V6과 같은 조건이다.
- p3park: pode1이 P-3에 한 바퀴 내내 서 있고 pode2도 P-2에 서 있다(주문 0건, v7_p3_parked.yaml).
  관제는 쉬는 운반 로봇에게 주문을 주므로, 다른 운반 로봇이 일하게 하면 pode1도 주문을 받아 P-3을 떠난다.
  시나리오에 로봇 하나만 주문에서 빼는 방법이 없어(fleet_setup은 가짜 로봇에만 고장을 넣는다) 둘 다 쉬게 했다.
  이렇게 하면 P-3에 선 로봇의 효과만 따로 잰다. 일하는 운반 로봇과의 만남은 fleet8이 잰다.
"""
from __future__ import annotations

from dataclasses import dataclass

LIMIT_S = 900.0  # 판 상한(시뮬 초)
END_AFTER_S = 3.0  # 끝 조건을 채운 뒤 이만큼 더 기록하고 끝낸다
CLEANER = "pode3"
TRANSPORTS = ("pode1", "pode2")


@dataclass(frozen=True)
class Scene:
    scenario: str  # gz.launch scenario 인자: 이름이거나 이 폴더의 파일 이름
    shipped: int  # 판 끝에 필요한 ORDER_SHIPPED 수(CLEAN_LAPS_END와 함께)
    local_file: bool = False  # scenario가 이 폴더의 yaml이면 True
    parked: str = ""  # 한 바퀴 내내 서 있어야 하는 운반 로봇(p3park: pode1)


SCENES = {
    "fleet8": Scene("gz_v7", 8),
    "p3park": Scene("v7_p3_parked.yaml", 0, local_file=True, parked="pode1"),
}

# 모든 칸이 같은 관제 값(12-05 V6과 같다: 정적 장애물 v2 켬, 한 바퀴, 가장자리 끔).
# run_yield.sh가 fleet_params.yaml 사본에서 이 줄과 칸의 줄을 바꾼다
BASE = {"clean_static_obstacle": "true", "clean_obstacle_skip_rest": "true",
        "clean_obstacle_wait_s": "5.0", "clean_max_laps": "1", "clean_edge_every": "0"}

# 칸: 비키기 관련 관제 값. 새 칸은 여기에 더하거나, run_yield.sh에 EXTRA_PARAMS="키=값 ..."로 넘긴다
# (G9b-b가 더할 새 파라미터. 빌드한 코드의 fleet_params.yaml에 그 키가 있어야 한다)
CELLS = {
    "baseline": {"clean_hold_check": "all", "clean_base_check": "all"},
    "stage0": {"clean_hold_check": "ahead", "clean_base_check": "ahead"},
    # 1단계(12-06 주 세션, 판 전): 비키기 v2 네 플래그를 머리 없는 판 "넷 다(eta 8)"와 같은 값으로 켜고,
    # hold · base 검사는 기준선(all)과 같게 둔다(코드 효과만 따로 잰다). CRITERIA.md 3.5절
    "stage1": {"clean_hold_check": "all", "clean_base_check": "all", "clean_meet_eta_s": "8.0",
               "clean_resume_pass_m": "0.30", "clean_split_line": "true", "clean_parked_static": "true"},
}

# 로봇 쪽(12-05 V6과 같다): 청소 로봇 FollowWall, static_watch 켬, 끼임 판정 match
NAV_OVERRIDES = "sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml"
LAUNCH_ARGS = ("layout:=v7", "monitor:=false", "sim_dock_stub:=true", "cleaners:=pode3", "gui:=false",
               "rviz:=none", "fleet_record:=true", "cleaner_follow_wall:=true", "cleaner_static_watch:=true")

# 지표가 따로 보는 줄(coverage.make_plan(v7)의 줄 번호). 아래 통로 = 가운데 진열대 남쪽(y < 0.30)의 줄,
# P-3 줄 = P-3(0.64, 0.10)에서 몸 지름 둘레 안을 지나는 줄(줄 12 서쪽 끝 0.06 m, 줄 13 서쪽 끝 0.14 m)
LOWER_AISLE = (9, 10, 11, 12, 13)
P3_LINES = (12, 13)


def parse_run(run_name: str) -> tuple[str, str, int]:
    """판 이름 <장면>_<칸>_<번호> -> (장면, 칸, 번호). 칸은 CELLS에 없어도 된다(EXTRA_PARAMS 칸)."""
    parts = run_name.split("_")
    if len(parts) != 3 or parts[0] not in SCENES or not parts[1] or not parts[2].isdigit():
        raise KeyError(run_name)
    return parts[0], parts[1], int(parts[2])


def cell_params(cell: str, extra: str = "") -> dict:
    """칸의 관제 값: BASE + CELLS[cell] + extra("키=값 키=값"). 모르는 칸은 extra가 있어야 한다."""
    if cell not in CELLS and not extra.strip():
        raise KeyError(f"unknown cell {cell!r}: add it to CELLS or pass EXTRA_PARAMS")
    out = {**BASE, **CELLS.get(cell, {})}
    for item in extra.split():
        key, sep, value = item.partition("=")
        if not sep or not key or not value:
            raise ValueError(f"bad EXTRA_PARAMS item {item!r} (want key=value)")
        out[key] = value
    return out
