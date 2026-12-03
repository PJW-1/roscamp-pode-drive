"""TT-75 Gazebo 판의 장면과 판 이름(판정 기준 docs/cleaner_static_obstacle_criteria_2026-12-03.md 0 · 1 · 3.1절).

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
    # 기준 0절 표
    "line": Scene("static_box", "box", (1.413, 0.638), "CLEAN_LAP_START"),
    "wide": Scene("static_box", "box", (0.375, 0.488), "CLEAN_LAP_START"),
    "edge": Scene("static_box", "box", (1.30, 0.086), "CLEAN_SENT", "edge 0"),
    "r2": Scene("static_person", "cylinder", (1.45, 0.15), "CLEAN_SENT", "edge 1"),
}


@dataclass(frozen=True)
class Board:
    group: str  # 기준 판 이름(G1 ...)
    scene: str  # SCENES 키, none이면 물체 없음
    clear: bool = False  # 첫 알림 뒤 5 s에 치운다
    edge_every: int = 0  # 관제 clean_edge_every
    watch: str = "true"  # gz.launch cleaner_static_watch
    manager: bool = True  # 관제 clean_static_obstacle
    fleet: bool = False  # 운반 로봇 둘 + 주문 8건(gz_v7)


GROUPS = {
    "g1": Board("G1", "line"),
    "g2": Board("G2", "line", clear=True),
    "g3": Board("G3", "wide"),
    "g4": Board("G4", "wide", clear=True),
    "g5": Board("G5", "none", edge_every=1),
    "g6": Board("G6", "none", fleet=True),
    "g7": Board("G7", "edge", edge_every=1),
    "g8a": Board("G8a", "r2", edge_every=1),
    "g8b": Board("G8b", "r2", edge_every=1, watch="progress"),
    # 판정 밖 참고(CPU 끔 판, 기준 3.5절): G5와 같은 설정의 끔
    "ref_off": Board("REF_OFF", "none", edge_every=1, watch="false", manager=False),
}
# 판 수(기준 3.1절)
COUNTS = {"g1": 3, "g2": 2, "g3": 3, "g4": 2, "g5": 3, "g6": 3, "g7": 3, "g8a": 2, "g8b": 2,
          "ref_off": 1}


def board_of(run_name: str) -> Board:
    """판 이름 <묶음>_<번호>(예: g1_2)의 Board."""
    group = run_name.rsplit("_", 1)[0]
    return GROUPS[group]


def all_runs() -> list[str]:
    return [f"{g}_{i}" for g, n in COUNTS.items() for i in range(1, n + 1)]
