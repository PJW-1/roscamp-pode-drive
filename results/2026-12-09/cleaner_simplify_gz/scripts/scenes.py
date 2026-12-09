"""청소 로봇 규칙 줄이기 Gazebo 판(2026-12-09)의 장면 · 칸 · 판 이름.

상자 판(box): G9 V1 장면(results/2026-12-06/cleaner_static_v3_gz/scripts/scenes.py "line")만 남겼다.
  상자 0.08 x 0.08 x 0.25 m를 줄 위 (1.413, 0.638)에 첫 CLEAN_LAP_START 뒤 놓고 치우지 않는다.
  판 이름 <칸>_<번호>(예: box_1). board_mover.py · run_box.sh · box_judge.py가 읽는다.
좁은 곳 판(narrow): G9b(results/2026-12-06/cleaner_yield_gz/scripts/scenes.py)의 fleet8 · p3park.
  판 이름 <장면>_<칸>_<번호>(예: fleet8_keep_2). end_watch.py · run_narrow.sh · narrow_judge.py가 읽는다.
칸 이름에는 밑줄을 쓰지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass

LIMIT_S = 900.0  # 판 상한(시뮬 초)
END_AFTER_S = 3.0  # 끝 조건을 채운 뒤 이만큼 더 기록하고 끝낸다
CLEANER = "pode3"
TRANSPORTS = ("pode1", "pode2")

# 모든 판이 같은 관제 값(한 바퀴, 가장자리 끔)
BASE = {"clean_max_laps": "1", "clean_edge_every": "0"}
# 주 세션이 더하는 새 키(기본 끔). 칸이 바꾸지 않는 키는 원본 값 그대로 둔다
NEW_KEYS = ("clean_box_skip", "clean_box_clear_m", "clean_keep_line", "clean_deadlock_s",
            "clean_box_nav", "clean_box_nav_s", "clean_box_stuck_max", "clean_box_retry", "clean_box_rejoin",
            "clean_box_nav_quit")

# launch 인자(main gz.launch.py에 있는 것만)
LAUNCH_ARGS = ("layout:=v7", "monitor:=false", "sim_dock_stub:=true", "cleaners:=pode3", "gui:=false",
               "rviz:=none", "fleet_record:=true", "cleaner_follow_wall:=true")


# ---- 상자 판 ----
@dataclass(frozen=True)
class Box:
    name: str = "static_box"
    xy: tuple = (1.413, 0.638)
    half: float = 0.04  # x 반폭
    height: float = 0.25
    trigger: str = "CLEAN_LAP_START"  # 이 사건 첫 번째 뒤에 놓는다
    half_y: float | None = None  # y 반폭(None이면 half)

    @property
    def hy(self) -> float:
        return self.half if self.half_y is None else self.half_y


BOX = Box()
# 시연 카트 크기(12-09 저녁 사용자): 가로(x, 줄 방향) 0.12, 세로(y) 0.10(0.08~0.10 중 큰 값), 라이다(0.125)보다 높게
CART = Box(half=0.06, half_y=0.05)
CART_CELLS = ("boxf", "boxr", "boxj", "boxq")


def box_for(cell: str) -> Box:
    """칸이 쓰는 상자(카트 칸은 CART, 그 밖은 옛 BOX)."""
    return CART if cell in CART_CELLS else BOX


SPAWN_CLEAR = 0.35  # 놓기 전에 청소 로봇 중심이 놓을 점에서 이만큼 밖
BOX_SCENARIO = "v7_cleaner_alone.yaml"  # 이 폴더의 파일
# 앞길 정지 판(12-09 저녁, 기준 문서 4절): boxa 상자 + 앞길 정지 + 규칙 1, lapa 상자 없음 + 앞길 정지 + 규칙 1,
# lapm 상자 없음 + main 값(앞길 정지 끔, 규칙 1 끔)
# 1단계(12-09 저녁, 기준 문서 5절): boxf 카트 상자 + 몸 모양 앞길 정지 + 규칙 1 + 막힌 뒤 Nav2 다리 + 갇힘 상한 3,
# lapf 상자 없음 + 같은 값
STAGE1 = {"clean_box_skip": "true", "clean_box_nav": "true", "clean_box_stuck_max": "3"}
# 1단계 고침 2(기준 문서 6절): 1단계 값 + 바퀴 끝 재시도. boxr 카트 상자, lapr 상자 없음
STAGE1B = {**STAGE1, "clean_box_retry": "true"}
# 2단계 줄 복귀(기준 문서 7절): 1단계 고침 2 값 + 줄 복귀. boxj 카트 상자
STAGE2 = {**STAGE1B, "clean_box_rejoin": "true"}
# 1단계 고침 3(기준 문서 8절): 1단계 고침 2 값 + Nav2 다리 바로 버림(갇힘 상한 고침은 코드에 늘 있음). boxq 카트, lapq 없음
STAGE1C = {**STAGE1B, "clean_box_nav_quit": "true"}
BOX_CELLS = {"box": {"clean_box_skip": "true"}, "boxa": {"clean_box_skip": "true"},
             "lapa": {"clean_box_skip": "true"}, "lapm": {}, "boxf": STAGE1, "lapf": STAGE1,
             "boxr": STAGE1B, "lapr": STAGE1B, "boxj": STAGE2, "boxq": STAGE1C, "lapq": STAGE1C}
NO_BOX_CELLS = ("lapa", "lapm", "lapf", "lapr", "lapq")
FOOTPRINT_STOP = ("cleaner_ahead_stop:=true", "cleaner_ahead_footprint:=true")
CELL_LAUNCH = {"boxa": ("cleaner_ahead_stop:=true",), "lapa": ("cleaner_ahead_stop:=true",),
               "boxf": FOOTPRINT_STOP, "lapf": FOOTPRINT_STOP, "boxr": FOOTPRINT_STOP, "lapr": FOOTPRINT_STOP,
               "boxj": FOOTPRINT_STOP, "boxq": FOOTPRINT_STOP, "lapq": FOOTPRINT_STOP}
AHEAD_CELLS = ("boxa", "lapa", "lapm", "boxf", "lapf", "boxr", "lapr", "boxj", "boxq", "lapq")  # ahead_judge.py가 판정하는 칸


def launch_args(cell: str) -> tuple:
    """칸의 launch 인자: 모든 판 공통 + 칸 몫."""
    return (*LAUNCH_ARGS, *CELL_LAUNCH.get(cell, ()))


def box_run(run_name: str) -> str:
    """판 이름 <칸>_<번호> -> 칸."""
    cell, _, num = run_name.rpartition("_")
    if cell not in BOX_CELLS or not num.isdigit():
        raise KeyError(run_name)
    return cell


# ---- 좁은 곳 판 ----
@dataclass(frozen=True)
class Scene:
    scenario: str  # gz.launch scenario 인자: 이름이거나 이 폴더의 파일 이름
    shipped: int  # 판 끝에 필요한 ORDER_SHIPPED 수(CLEAN_LAPS_END와 함께)
    local_file: bool = False


SCENES = {
    "fleet8": Scene("gz_v7", 8),
    "p3park": Scene("v7_p3_parked.yaml", 0, local_file=True),
}
NARROW_CELLS = {"main": {}, "keep": {"clean_keep_line": "true"}}


def parse_run(run_name: str) -> tuple[str, str, int]:
    """판 이름 <장면>_<칸>_<번호> -> (장면, 칸, 번호). 칸은 NARROW_CELLS에 없어도 된다(옛 판 판정용)."""
    parts = run_name.split("_")
    if len(parts) != 3 or parts[0] not in SCENES or not parts[1] or not parts[2].isdigit():
        raise KeyError(run_name)
    return parts[0], parts[1], int(parts[2])


def cell_params(kind: str, cell: str) -> dict:
    """칸의 관제 값: BASE + 칸 값. kind는 box 또는 narrow."""
    cells = BOX_CELLS if kind == "box" else NARROW_CELLS
    if cell not in cells:
        raise KeyError(f"unknown {kind} cell {cell!r}")
    return {**BASE, **cells[cell]}
