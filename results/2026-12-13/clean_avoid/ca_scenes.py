"""clean_avoid Gazebo 판(2026-12-13)의 장면 · 관제 값 · launch 인자. ca_mover.py · run_ca.sh · ca_judge.py가 읽는다.

판 이름 <장면>_<번호>(예: s1_2). 장면은 모두 청소 로봇 혼자(v7_cleaner_alone.yaml, pode3가 P-1에서 출발, 주문 없음)이고
물체만 더한다. 물체는 첫 CLEAN_LAP_START 뒤(청소 로봇 중심이 물체 중심에서 SPAWN_CLEAR 밖일 때) 놓고 판 끝 기록 뒤에만 치운다.
물체 크기는 이 장면 표에만 있다(관제 기능 코드에는 없다).

청소 줄(fleet_core CleanPlan(v7, edge_corner_radius_m 0.12).lines, 번호는 사건 "line k"와 같은 0부터):
  줄 0 (0.1375, 0.3125) -> (0.5875, 0.3125) 동쪽, 줄 1 y 0.4125(서쪽), 줄 2 y 0.4875, 줄 3 y 0.5875, 줄 4 y 0.6625(서쪽 홀)
  줄 5 (0.6625, 0.6375) -> (1.1625, 0.6375), 줄 6 (1.1625, 0.6375) -> (1.6625, 0.6375) 동쪽(가운데 통로, 북쪽 진열대
  아래 면 y 0.754와 남쪽 진열대 위 면 y 0.404 사이), 줄 7 · 8 y 0.5375(같은 통로, 서쪽)
몸: fleet_core.coverage.FOOTPRINT(반폭 0.056, 앞 0.040, 뒤 0.076, 반경 0.0844).
공유 구역이 아닌 지점(쥐기 규칙이 걸리는 곳): W (1.887, 0.495), W_F (1.83, 0.465), O (0.285, 0.887), O_F (0.315, 0.83),
  W_X (1.8028, 0.8446), O_X (0.71, 0.882). 과제 지시로 O_IN (0.49, 0.625)도 0.25 m 밖에 둔다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

LIMIT_S = 900.0  # 판 상한(시뮬 초)
END_AFTER_S = 3.0  # CLEAN_LAPS_END 뒤 이만큼 더 기록하고 끝낸다
CLEANER = "pode3"
# 놓기 전에 청소 로봇 중심이 물체 중심에서 이만큼 밖. 옛 board_mover는 0.35였으나 S1 상자는 P-1에서 0.36 m라 그 값이면
# 놓기가 조금만 늦어도 로봇이 줄 0을 지난 뒤에야 놓인다. 0.25는 몸 반경 0.085 + 물체 반대각 0.078보다 크고, P-1 · E-1 ·
# 줄 0 시작점(물체 중심에서 0.28 m 이상)에서도 놓인다
SPAWN_CLEAR = 0.25
SCENARIO = "v7_cleaner_alone.yaml"  # 이 폴더의 파일
TRIGGER = "CLEAN_LAP_START"

# 관제 파라미터 사본에서 바꾸는 키(이 넷만. 설치본에 키가 없으면 판을 시작하지 않는다)
PARAMS = {"clean_avoid": "true", "clean_edge_every": "1", "clean_edge_corner_radius_m": "0.12",
          "clean_max_laps": "1"}
# launch 인자(scenario · fleet_params_file · result_dir는 실행기가 더한다)
LAUNCH_ARGS = ("layout:=v7", "monitor:=false", "sim_dock_stub:=true", "cleaners:=pode3", "gui:=false",
               "rviz:=none", "fleet_record:=true", "cleaner_follow_wall:=false", "cleaner_plan_keep:=false")


@dataclass(frozen=True)
class Obj:
    name: str  # Gazebo 모델 이름(판마다 같은 이름, 판 끝에 치운다)
    xy: tuple  # 중심 (x, y)
    half: float  # x 반폭
    half_y: float  # y 반폭
    line: int  # 이 물체가 막는 청소 줄 번호(판정 b · c · d가 보는 줄)
    height: float = 0.25  # 라이다(0.125)보다 높게

    @property
    def hy(self) -> float:  # board_mover.sdf가 읽는 이름
        return self.half_y

    def rect(self) -> tuple:
        return (self.xy[0] - self.half, self.xy[1] - self.half_y, self.xy[0] + self.half, self.xy[1] + self.half_y)


@dataclass(frozen=True)
class Scene:
    objects: tuple  # Obj들
    around: bool  # True: 물체 너머 같은 줄에 빈 자리가 있어 돌아간다(판정 c). False: 줄 끝까지 막혀 남은 줄을 건너뛴다(판정 d)
    note: str


SCENES = {
    # S1 탁 트인 서쪽 홀, 줄 0(y 0.3125) 위 상자 0.08 x 0.08, 중심을 줄에서 0.01 m 남쪽(y 0.3025)에 둬 줄 1과 떨어뜨렸다.
    #   상자 x 0.38 ~ 0.46, y 0.2625 ~ 0.3425: 줄 0 몸 띠(y 0.2565 ~ 0.3685) 안, 줄 1 몸 띠(y 0.3565 ~ 0.4685)와 0.014 m 떨어짐,
    #   아래쪽에 다른 줄 없음. 너머 빈 자리: 상자 동쪽 면 0.46 + 몸 뒤 0.076 = 0.536 < 줄 끝 0.5875.
    #   멈출 자리는 상자 앞(x 약 0.15 ~ 0.19, 줄 시작 0.1375 바로 뒤). 가장자리 바퀴 경로(서쪽 벽 x 0.086)와 중심 0.24 m.
    #   공유 아닌 지점에서 가장 가까운 것 O_F 0.49 m, O_IN과 0.28 m.
    "s1": Scene((Obj("ca_box", (0.42, 0.3025), 0.04, 0.04, 0),), True, "box on line 0, open west hall"),
    # S2 가운데 통로, 줄 6 위 카트 0.12 x 0.10(12-09 boxq · 12-10 cartq와 같은 자리 · 크기). 카트 x 1.353 ~ 1.473,
    #   y 0.588 ~ 0.688. 남쪽 진열대(동) 위 면 0.404까지 0.184 m 틈(몸 폭 0.112가 지남), 북쪽 진열대 아래 면까지 0.066 m(못 지남).
    #   너머 빈 자리: 1.473 + 0.076 = 1.549 < 줄 끝 1.6625. 줄 7 몸 띠(y 0.4815 ~ 0.5935)와 0.005 m 겹친다(줄 7도 막힐 수 있다, 기록만).
    #   멈출 자리 약 (1.18, 0.637), 너머 약 (1.56, 0.637): W_F와 0.32 m, 카트는 W_F와 0.39 m.
    "s2": Scene((Obj("ca_cart", (1.413, 0.638), 0.06, 0.05, 6),), True, "cart on line 6, middle aisle"),
    # S3 줄 0 끝을 막는 판자 0.12 x 0.08(S1과 같은 줄 · 같은 y 0.3025, 동쪽으로 길게). 판자 x 0.43 ~ 0.55, y 0.2625 ~ 0.3425.
    #   너머 빈 자리가 없다: 0.55 + 0.076 = 0.626 > 줄 끝 0.5875. 남은 줄(멈춘 자리 ~ 줄 끝)을 건너뛰고, 바퀴 끝에 한 번 더 보고
    #   그래도 막혀 CLEAN_SKIPPED. 줄 1 몸 띠와 0.014 m 떨어짐. O_IN과 0.28 m. 가장자리 다리 끝점 (0.6875, 0.1375)과 중심 0.19 m
    #   (몸 반경 0.085를 빼도 0.10 m).
    "s3": Scene((Obj("ca_board", (0.49, 0.3025), 0.06, 0.04, 0),), False, "board to the end of line 0"),
}

# 쥐기 규칙이 판정 대상이 되지 않게 물체 · 멈출 자리와 떨어뜨릴 지점과 거리(시험 test_ca_judge가 본다)
NON_SHARED = {"W": (1.887, 0.495), "W_F": (1.83, 0.465), "O": (0.285, 0.887), "O_F": (0.315, 0.83),
              "W_X": (1.8028, 0.8446), "O_X": (0.71, 0.882), "O_IN": (0.49, 0.625)}
HOLD_CLEAR_M = 0.25


def parse_run(run_name: str) -> tuple[str, int]:
    """판 이름 <장면>_<번호> -> (장면, 번호)."""
    scene, _, num = run_name.rpartition("_")
    if scene not in SCENES or not num.isdigit():
        raise KeyError(run_name)
    return scene, int(num)


def rect_point_gap(rect, p) -> float:
    x0, y0, x1, y1 = rect
    return math.hypot(max(x0 - p[0], 0.0, p[0] - x1), max(y0 - p[1], 0.0, p[1] - y1))
