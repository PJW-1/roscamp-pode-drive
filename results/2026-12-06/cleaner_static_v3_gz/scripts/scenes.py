"""TT-75 v3 Gazebo 판(관제 v3: 가장자리 물러나기 한도 · 미룬 줄 몸 틈 검사)의 장면과 판 이름.
기준 docs/cleaner_static_v3_gz_criteria_2026-12-06.md(조정자가 쓴다). 장면 · 묶음은 12-05 재판
(docs/cleaner_static_v2_gz_rerun_criteria_2026-12-05.md)과 같고, 판 수 · 순서만 바꿨다:
V5 한 판(앞 단계) -> V3 -> V7 -> V2 -> V1 -> V8b 한 판, 13판. 여유 판 V6 한 판.

장면 자리 · 크기 · 놓는 때는 12-03 기준 1.1절과 같다(12-04 results/2026-12-04/cleaner_static/scripts/scenes.py).
board_mover.py(장면 놓기), run_boards.sh(launch 인자), analyze.py(판정)가 함께 읽는다.
"""
from __future__ import annotations

from dataclasses import dataclass

BOX_HALF = 0.04  # 0.08 x 0.08 x 0.25 m 상자(sim/fleet_gz_sim/obstacles/v7_corridor_box.yaml과 같은 크기)
BOX_HEIGHT = 0.25
CYLINDER_R = 0.05  # R2 꼴 원기둥(FollowWall 브랜치 보고서 11.8.8과 같은 크기)
CYLINDER_HEIGHT = 0.25
SPAWN_CLEAR = 0.35  # 놓기 전에 모든 로봇 중심이 놓을 점에서 이만큼 밖
CLEAR_AFTER_S = 5.0  # 치우는 판: 그 물체에 대한 첫 CLEAN_OBSTACLE 뒤 시뮬 5 s
LIMIT_S = 900.0  # 판 상한(시뮬)
ALERT_NEAR = 0.10  # 알림 점이 물체에서 이 안이면 그 물체의 알림


@dataclass(frozen=True)
class Scene:
    name: str
    shape: str  # box, cylinder
    xy: tuple
    trigger: str  # 이 사건 코드 첫 번째 뒤에 놓는다
    detail: str = ""  # 비지 않으면 detail이 이것으로 시작하는 사건만


SCENES = {
    # 12-03 기준 0절 표
    "line": Scene("static_box", "box", (1.413, 0.638), "CLEAN_LAP_START"),
    "wide": Scene("static_box", "box", (0.375, 0.488), "CLEAN_LAP_START"),
    "edge": Scene("static_box", "box", (1.30, 0.086), "CLEAN_SENT", "edge 0"),
    "r2": Scene("static_person", "cylinder", (1.45, 0.15), "CLEAN_SENT", "edge 1"),
}


@dataclass(frozen=True)
class Board:
    group: str  # 기준 판 이름(V1 ...)
    scene: str  # SCENES 키, none이면 물체 없음
    clear: bool = False  # 첫 알림 뒤 5 s에 치운다
    edge_every: int = 0  # 관제 clean_edge_every
    # gz.launch cleaner_static_watch. progress = 감지 끔(static_watch.detect: false), 끼임 판정만
    # (pode/pode_nav_config/launch/pode_nav_params.py with_static_watch, 12-04 G8b와 같은 길)
    watch: str = "true"
    fleet: bool = False  # 운반 로봇 둘 + 주문 8건(gz_v7)


# 관제 쪽은 모든 판이 같다(기준 1.1절). run_boards.sh가 fleet_params.yaml 사본에서 이 줄들을 바꾼다
MANAGER = {"clean_static_obstacle": "true", "clean_obstacle_skip_rest": "true",
           "clean_obstacle_wait_s": "5.0", "clean_max_laps": "1"}
# 로봇 쪽(기준 1.1절): 저장소 안 경로. run_boards.sh가 판 전에 있는지 보고, 판 중에 실제 값을 확인한다
NAV_OVERRIDES = "sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml"
PROGRESS_MODE = "match"

GROUPS = {
    "v5": Board("V5", "none", edge_every=1),
    "v8b": Board("V8b", "r2", edge_every=1, watch="progress"),
    "v1": Board("V1", "line"),
    "v2": Board("V2", "line", clear=True),
    "v3": Board("V3", "wide"),
    "v7": Board("V7", "edge", edge_every=1),
    "v6": Board("V6", "none", fleet=True),
}
# 판 수(12-06 v3 판. 12-05 재판은 v5 3 · v8b 2 · v6 3)
COUNTS = {"v5": 1, "v8b": 1, "v1": 3, "v2": 2, "v3": 3, "v7": 3, "v6": 1}
# 판 순서(12-06 v3 판: 고친 V3 · V7을 먼저). V6은 여유 판이라 all에 넣지 않고 따로 부른다(run_boards.sh spare)
ORDER = ["v5", "v3", "v7", "v2", "v1", "v8b"]
SPARE = ["v6"]
# 이 묶음의 판이 하나라도 불합격 · 판정 못 함이면 그 묶음을 마친 뒤 다음 묶음을 돌리지 않는다. V5(v5_1)만
GATES = ("v5",)


def board_of(run_name: str) -> Board:
    """판 이름 <묶음>_<번호>(예: v1_2)의 Board. 번호는 1부터 COUNTS까지."""
    group, _, num = run_name.rpartition("_")
    if group not in GROUPS or not num.isdigit() or not 1 <= int(num) <= COUNTS[group]:
        raise KeyError(run_name)
    return GROUPS[group]


def runs_of(groups) -> list[str]:
    return [f"{g}_{i}" for g in groups for i in range(1, COUNTS[g] + 1)]
