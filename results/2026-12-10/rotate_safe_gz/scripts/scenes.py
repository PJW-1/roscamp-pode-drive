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
    """칸의 관제 값: BASE + 칸 값. kind는 box, narrow 또는 rs(회전 안전 판, 칸 new의 덮어쓰기는 run_cell.sh가 더함)."""
    cells = {"box": BOX_CELLS, "narrow": NARROW_CELLS, "rs": {c: {} for c in RS_CELLS}}[kind]
    if cell not in cells:
        raise KeyError(f"unknown {kind} cell {cell!r}")
    return {**BASE, **cells[cell]}


# ---- 회전 안전 판(2026-12-10, 집 PC) ----
# 판 이름 <장면>_<칸>_<번호>(예: cartn_new_2). cart_mover.py · run_cell.sh · rs_judge.py가 읽는다.
# 카트는 모두 CART(0.12 x 0.10 x 0.25 m, x가 긴 쪽)이고 판 동안 치우지 않는다(판 끝 기록 뒤에만 치움).
# v7 고체(fleet_core fleet_map v7 bounds · sim_shelves): 바깥 벽 x 0 ~ 1.98, y 0 ~ 0.98, 남쪽 진열대 서 (0.704, 0.364)-(1.014, 0.404),
#   동 (1.264, 0.364)-(1.574, 0.404), 북쪽 진열대 (0.654, 0.754)-(1.574, 0.794), 주차 칸막이 x 0.24 ~ 0.26 · 0.50 ~ 0.52, y 0 ~ 0.1.
# 청소 줄(coverage.make_plan v7): 줄 1 y 0.4125, 줄 2 y 0.4875(x 0.1375 ~ 0.6125), 줄 3 y 0.5875, 줄 12 y 0.1375(x 0.6875 ~ 1.2875),
#   줄 13 y 0.2375(x 0.6625 ~ 1.2625). 몸 반폭 0.056(FOOTPRINT y), 발자국 반경 0.085.
@dataclass(frozen=True)
class RsScene:
    scenario: str  # 이 폴더의 시나리오 파일
    robots: tuple  # 판정 · 기록하는 로봇
    cart: tuple | None  # 카트 중심 (x, y). None이면 카트 없음
    trigger: str  # 카트를 놓을 때: CLEAN_LAP_START(첫 바퀴 시작 뒤) 또는 start(판 처음, 로봇이 비켜 있을 때)
    shipped: int  # 판 끝에 필요한 ORDER_SHIPPED 수(청소 장면 0)
    cleaner: bool  # 청소 로봇 장면(CLEAN_LAPS_END로 끝, 바퀴 끝 · CLEAN_STUCK을 본다)
    expect_block: bool  # 카트 앞 BLOCKED를 판정 항목으로 보는가(아니면 적기만)
    expect_done: bool = True  # R4 끝남을 판정 항목으로 보는가(아니면 적기만)


T2_SCENARIO = "v7_t2_orders.yaml"
RS_SCENES = {
    # 카트 없는 한 바퀴(lapm 칸과 같은 관제 값 · launch 인자). 도구 확인 · 덮음 기준
    "lap": RsScene(BOX_SCENARIO, (CLEANER,), None, "CLEAN_LAP_START", 0, True, False),
    # ① 지금 자리(12-09 boxq와 같은 자리 · 크기): 줄 6 위 (1.413, 0.638). 카트 x 1.353 ~ 1.473, y 0.588 ~ 0.688,
    #   남쪽 진열대(동) 위 면 y 0.404까지 0.184 m 틈(줄 7이 지나고 몸 띠와 5 mm 겹침). boxq_2 · boxq_5가 이 틈에서 돌다 닿았다
    "cartq": RsScene(BOX_SCENARIO, (CLEANER,), (1.413, 0.638), "CLEAN_LAP_START", 0, True, True),
    # (가) 서쪽 홀 가운데 줄 2 위. 카트 x 0.315 ~ 0.435, y 0.4375 ~ 0.5375. 가장 가까운 고체: 남쪽 진열대(서) 북서 모서리
    #     (0.704, 0.404)까지 0.271 m, 그다음 서쪽 벽 0.315, 주차 칸막이 위 끝(y 0.1) 0.3375, 위 벽 0.4425(모두 0.27 m 넘는 넓은 곳).
    #     줄 1 · 줄 3 몸 띠와 6 mm씩 겹친다(그 두 줄도 카트에 막힐 수 있다)
    "cartw": RsScene(BOX_SCENARIO, (CLEANER,), (0.375, 0.4875), "CLEAN_LAP_START", 0, True, True),
    # (나) 남쪽 진열대(서) 아래 줄 12 위. 카트 x 0.80 ~ 0.92(진열대 x 0.704 ~ 1.014 안), y 0.0875 ~ 0.1875:
    #     진열대 아래 면 y 0.364까지 0.364 - 0.1875 = 0.1765 m 틈(줄 13이 지남, 몸 띠 0.1815 ~ 0.2935가 카트와 6 mm 겹침),
    #     아래 벽까지 0.0875 m(몸 폭 0.112보다 좁아 못 지남). 지금 자리 줄 6 (1.413, 0.638)이 남쪽 진열대와 0.588 - 0.404 =
    #     0.184 m 틈을 두고 줄 7 몸 띠와 5 mm 겹치는 것과 같은 꼴
    "cartn": RsScene(BOX_SCENARIO, (CLEANER,), (0.86, 0.1375), "CLEAN_LAP_START", 0, True, True),
    # ③ 급행 차선(W_X -> O_X, follow_path express, y 0.882) 가운데. 카트 y 0.832 ~ 0.932: 북쪽 진열대 위 면(0.794)까지
    #   0.038, 위 벽까지 0.048이라 차선이 막힌다. 지도 최단 길에서 W -> O는 W -> W_X -> O_X -> O(모두 follow_path)라
    #   출고하러 가는 운반 로봇은 모두 이 차선을 지난다
    #   카트가 차선을 다 막으므로 출고 끝(R4)은 관제의 길 바꾸기에 달려 적기만 한다(12-10 판 전 기준)
    "tfix": RsScene(T2_SCENARIO, TRANSPORTS, (1.20, 0.882), "start", 2, False, True, False),
    # ④ (나)와 같은 카트 자리. P-3 · P-2 -> W의 최단 길은 E-3 -> Q2(nav_goal, 지도 v7 HALL 자유 연결, plan_split 기본 끔이라
    #   나누지 않음). 곧은 선 E-3 (0.64, 0.24) -> Q2 (1.66, 0.15)는 x 0.86에서 y 약 0.221이라 몸 아래 끝 0.165가 카트 위 끝
    #   0.1875 안: Nav2가 카트와 진열대 사이 0.1765 m 통로(몸 중심 y 0.2435 ~ 0.308)로 짜거나 진열대 서쪽 끝을 돌아간다
    "tnav": RsScene(T2_SCENARIO, TRANSPORTS, (0.86, 0.1375), "start", 2, False, False),
}
# main: 바탕 빌드 기본값(덮어쓰기 없음). new: 환경 변수 덮어쓰기(run_cell.sh 머리말).
# off: new와 같은 관제 값 · launch 값에서 pode_fsm 새 동작(PODE_FSM_OVERRIDES)만 뺀 칸
RS_CELLS = ("main", "new", "off")
CART_CLEAR = 0.05  # start 놓기: 모든 로봇의 중심과 카트 사각형 거리가 발자국 반경(0.085) + 이 값 넘을 때
REACH = 0.085  # 발자국 반경(fleet_core.coverage.FOOTPRINT 꼭짓점 최대 거리 0.0844를 올림)
TRANSPORT_LAUNCH = ("layout:=v7", "monitor:=false", "sim_dock_stub:=true", "gui:=false", "rviz:=none",
                    "fleet_record:=true")


def rs_run(run_name: str) -> tuple[str, str, int]:
    """판 이름 <장면>_<칸>_<번호> -> (장면, 칸, 번호)."""
    parts = run_name.split("_")
    if len(parts) != 3 or parts[0] not in RS_SCENES or parts[1] not in RS_CELLS or not parts[2].isdigit():
        raise KeyError(run_name)
    return parts[0], parts[1], int(parts[2])


def rs_launch_args(scene: str) -> tuple:
    """장면의 기본 launch 인자(칸 new의 덧붙임은 run_cell.sh가 더한다). 청소 장면은 lapm 칸과 같다."""
    return launch_args("lapm") if RS_SCENES[scene].cleaner else TRANSPORT_LAUNCH


def rs_cart_rect(scene: str):
    """장면 카트의 사각형 (x0, y0, x1, y1). 카트가 없으면 None."""
    xy = RS_SCENES[scene].cart
    return None if xy is None else (xy[0] - CART.half, xy[1] - CART.hy, xy[0] + CART.half, xy[1] + CART.hy)
