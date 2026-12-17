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
  W_X (1.8028, 0.8446), O_X (0.71, 0.882). O_IN (0.49, 0.625)도 0.25 m 밖에 둔다(12-12 창 1이 정한 것, 새 S1 s1b는 뺀다).
"""
from __future__ import annotations

import math
import os
import re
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


# 12-13 판 값. apply_env는 늘 이것에서 시작한다(모듈을 읽을 때의 환경과 관계없이)
BASE_PARAMS, BASE_LAUNCH_ARGS = dict(PARAMS), LAUNCH_ARGS
# CA_DETOUR_HALF는 평범한 소수만(예 0.115): 실행기의 sed 뒤 grep과 YAML이 같은 수로 읽는 꼴
# 맨 앞 0은 하나만(YAML은 08을 문자열로, 010을 8진수로 읽는다). 정수 세 자리 · 소수 여섯 자리까지(아주 작은 값이 0.0으로,
# 아주 큰 값이 inf로 읽히지 않게)
PLAIN_DECIMAL = re.compile(r"(0|[1-9][0-9]{0,2})(\.[0-9]{1,6})?")


def apply_env(env=os.environ) -> tuple[dict, tuple]:
    """띠 반폭 판(12-13 14:30 지시)용. 둘 다 없으면 BASE_PARAMS · BASE_LAUNCH_ARGS 그대로(12-13 판과 같다).

    CA_DETOUR_HALF: 다섯째 키 clean_avoid_detour_half_m을 이 값으로 바꾼다(돌아가는 다리 띠 검사 반폭).
    CA_PATH_CHECK=1: clean_avoid_path_check를 켠다(사용자 12-13 18:30 지시 B3, 돌아가는 다리를 planner 길로 검사). 0이나
      빈 값이면 키를 넣지 않는다(설치본 기본 끔). 그 밖의 값은 거절한다.
    CA_EDGE_GAP: 가장자리 틈 고침 판(사용자 12-14). 키 clean_edge_gap_m을 이 값으로 더한다(평범한 소수만, 예 0.045).
      빈 값이면 키를 넣지 않는다(설치본 기본 0 = coverage 기본 3 cm). 범위(0.03 ~ 0.06)는 관제가 params를 읽을 때 본다.
    CA_EDGE_END: 가장자리 다리 끝점 안쪽으로(사용자 12-17 D29). 키 clean_edge_end_in_m을 이 값으로 더한다(예 0.075).
    CA_GUI=1: 청소 장면 실행기(run_ca.sh)에서만 Gazebo 창과 pode3 Nav2 rviz를 띄운다(보기 판, 판정하지 않음).
      H4 실행기(run_h4_ca.sh)는 launch 인자를 따로 적으므로 이 값을 보지 않는다.
    """
    params, args = dict(BASE_PARAMS), BASE_LAUNCH_ARGS
    half = env.get("CA_DETOUR_HALF", "")
    if half:
        if not PLAIN_DECIMAL.fullmatch(half):
            raise ValueError(f"CA_DETOUR_HALF must be a plain decimal like 0.115, got {half!r}")
        params["clean_avoid_detour_half_m"] = half
    path = env.get("CA_PATH_CHECK", "")
    if path == "1":
        params["clean_avoid_path_check"] = "true"
    elif path not in ("", "0"):
        raise ValueError(f"CA_PATH_CHECK must be 1, 0 or empty, got {path!r}")
    gap = env.get("CA_EDGE_GAP", "")
    if gap:
        if not PLAIN_DECIMAL.fullmatch(gap):
            raise ValueError(f"CA_EDGE_GAP must be a plain decimal like 0.045, got {gap!r}")
        params["clean_edge_gap_m"] = gap
    end_in = env.get("CA_EDGE_END", "")
    if end_in:
        if not PLAIN_DECIMAL.fullmatch(end_in):
            raise ValueError(f"CA_EDGE_END must be a plain decimal like 0.075, got {end_in!r}")
        params["clean_edge_end_in_m"] = end_in
    if env.get("CA_GUI", "") == "1":
        args = tuple("gui:=true" if a == "gui:=false" else "rviz:=pode3" if a == "rviz:=none" else a
                     for a in args)
    return params, args


PARAMS, LAUNCH_ARGS = apply_env()


@dataclass(frozen=True)
class Obj:
    name: str  # Gazebo 모델 이름(판마다 같은 이름, 판 끝에 치운다)
    xy: tuple  # 중심 (x, y)
    half: float  # x 반폭
    half_y: float  # y 반폭
    line: int  # 이 물체가 막는 청소 줄 번호(판정 b · c · d가 보는 줄)
    height: float = 0.25  # 라이다(0.125)보다 높게
    more_lines: tuple = ()  # 판정 b · c를 같이 보는 다른 줄(물체 하나가 여러 줄 몸 자리를 막을 때, 새 S1)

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
    near_ok: tuple = ()  # HOLD_CLEAR_M 안에 둬도 되는 NON_SHARED 지점 이름(까닭은 장면 주석에)


SCENES = {
    # S1 탁 트인 서쪽 홀, 줄 0(y 0.3125) 위 상자 0.08 x 0.08, 중심 (0.40, 0.28). 상자 x 0.36 ~ 0.44, y 0.24 ~ 0.32.
    #   clean_avoid의 몸 자리(줄 중심에서 원 0.085 + 칸 반)로 줄 0만 막히고 줄 1(y 0.4125)은 막히지 않는다(창 1이
    #   v7 계획 · 0.01 m 비용 지도 꼴로 확인). 너머 빈자리(몸 0.085 + 여유 0.03): 줄 위 s 약 0.42, 남은 줄 약 0.03 m.
    #   줄 시작(0.1375)에서 상자 앞면까지 0.22 m라 줄을 시작하자마자 멈춘다(앞 0.20 m 검사). 놓기 틈(0.25 m)을 지키려고
    #   더 서쪽에 두지 않았다(나가는 길 (0.12, 0.24)에서 0.28 m, 줄 시작에서 0.26 m).
    "s1": Scene((Obj("ca_box", (0.40, 0.28), 0.04, 0.04, 0),), True, "box on line 0, open west hall"),
    # S2 가운데 통로, 줄 6 위 카트 0.12 x 0.10(12-09 boxq · 12-10 cartq와 같은 자리 · 크기). 카트 x 1.353 ~ 1.473,
    #   y 0.588 ~ 0.688. 남쪽 진열대(동) 위 면 0.404까지 0.184 m 틈(몸 폭 0.112가 지남), 북쪽 진열대 아래 면까지 0.066 m(못 지남).
    #   너머 빈자리(몸 0.085 + 여유 0.03): 줄 위 약 (1.605, 0.6375) < 줄 끝 1.6625. 줄 7도 몸 자리에 걸린다(기록만).
    #   멈출 자리 약 (1.18, 0.637), 너머 약 (1.605, 0.6375): W_F와 0.28 m, 카트는 W_F와 0.39 m.
    "s2": Scene((Obj("ca_cart", (1.413, 0.638), 0.06, 0.05, 6),), True, "cart on line 6, middle aisle"),
    # S3 줄 0 끝을 막는 판자 0.12 x 0.08, 중심 (0.49, 0.28). 판자 x 0.43 ~ 0.55, y 0.24 ~ 0.32. 줄 0만 막힌다.
    #   너머 빈자리가 없다(0.55 + 0.12 > 줄 끝 0.5875). 남은 줄을 건너뛰고, 바퀴 끝에 한 번 더 보고 그래도 막혀 CLEAN_SKIPPED.
    "s3": Scene((Obj("ca_board", (0.49, 0.28), 0.06, 0.04, 0),), False, "board to the end of line 0"),
    # 새 S1(12-13 14:45 지시: 상자를 줄 1이나 2로, 상자 크기는 S1과 같다). 판 이름 s1b_<번호>(12-13 s1 판을 다시 판정할 수
    #   있게 s1은 그대로 둔다). 상자 0.08 x 0.08, 중심 (0.375, 0.4875) = 줄 2 위. 상자 x 0.335 ~ 0.415, y 0.4475 ~ 0.5275.
    #   줄 1(y 0.4125, 면까지 0.035)은 몸 띠(반폭 0.056)에, 줄 3(y 0.5875, 0.06)은 clean_avoid 감지 원(몸 반지름 0.085 + 칸 반)에
    #   걸려 셋 다 판정 줄(b · c, 줄 3은 곧게 가면 몸 틈 0.004 m라 감지가 먼저 멈춘다). 줄 0 · 4는 면까지 0.135 m로
    #   감지(몸 0.085 + 칸 0.025, 창 1 기준 0.13 이상이면 확실히 밖) 밖. 셋 다 0.115 계산 표에서 "전부"인 줄.
    #   창 1이 단위 시험 World(실제 교통 층 코드, 0.025 m 치명 칸)로 0.115에서 확인: 줄마다 줄 시작에서 멈추고(시작에서 상자 면까지
    #   0.17 ~ 0.22 m < 앞 0.20 m + 몸 0.085) 돌아가 복귀점 줄 1 x 0.212 · 줄 2 x 0.563 · 줄 3 x 0.212(남은 줄 0.075 · 0.05 ·
    #   0.075 m)에서 같은 줄을 다시 보낸다(상자를 칸 반 키우면 줄 1 복귀점 0.187). 기본 반폭 0.185에서는 줄 1 · 2는 같고 줄 3만
    #   OUT_DOCK 금지 구역(띠 0.1775 m)에 걸려 거절된다.
    #   O_IN (0.49, 0.625)과 상자 0.12 m, 줄 3 띠가 O_IN을 쥔다: 이 장면은 청소 로봇 혼자이고 O_IN은 공유 구역(HALL) 지점이라
    #   쥐기 규칙이 거절하지 않는다. 0.25 m 규칙(12-12 창 1이 정한 것, 사용자 지시 아님)은 서쪽 홀 줄 1 ~ 3에서 지킬 수 없어 뺀다.
    "s1b": Scene((Obj("ca_box", (0.375, 0.4875), 0.04, 0.04, 2, more_lines=(1, 3)),), True,
                 "box on line 2 (also blocks lines 1 and 3), open west hall", near_ok=("O_IN",)),
    # E0 가장자리 틈 고침 판(사용자 12-14): 물체 없이 한 바퀴(줄 14개 → 가장자리 다리 4개 → 집). 판정 모드 edge.
    #   12-13 A3 s2 1판은 가장자리 다리 2 끝(동쪽 벽) 제자리 회전에서 몸이 벽에 0.7 mm 들어갔다(틈 3 cm 선, 여유 1.5 mm).
    "e0": Scene((), False, "no object: one lap with the edge lap (edge gap fix, 12-14)"),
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
