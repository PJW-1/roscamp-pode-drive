"""MPPI 주행 품질 튜닝(12-02 단계 0b) 후보의 nav_overrides 파일을 만든다.
  python3 tools/nav_bench/mppi_tune.py OUT.yaml L1 S_once S_dis015+G_noangle ...
후보 id마다 FollowPathMPPI(RotationShim + MPPI)를 베끼고 L1 값과 TimingShim(실물 MPPI=1과 같은 끼움)을 넣은 뒤
id의 바꿀 값만 덮는다. '+'로 이은 id는 값을 차례로 겹친다. controller 이름은 FollowPathMPPI_<id>('+'는 '_')다.
기준 문서: docs/mppi_sim_tune_criteria_2026-12-02.md 5절.
"""
import copy
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
NAV2 = ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
MPPI_PLUGIN = "nav2_mppi_controller::MPPIController"
TIMING_SHIM = "pode_timing_shim::TimingShim"
DELAY_COMP = "pode_delay_comp::DelayCompShim"
L1 = {"batch_size": 500, "time_steps": 56, "model_dt": 0.05}
VX_MAX = 0.12  # nav_speed.yaml
TIMING = {"summary_period_s": 10.0, "slow_ms": 50.0, "summary_level": "info"}

# 후보: 바꿀 값. 점은 critic 안의 키
CANDIDATES = {
    "L1": {},
    "S_once": {"rotate_to_heading_once": True},
    "S_050": {"angular_dist_threshold": 0.5},
    "S_0785": {"angular_dist_threshold": 0.785},
    "S_dis015": {"angular_disengage_threshold": 0.15},
    "S_open": {"closed_loop": False},
    "G_noangle": {"GoalAngleCritic.enabled": False},
    "G_angle010": {"GoalAngleCritic.threshold_to_consider": 0.10},
    "G_angle1": {"GoalAngleCritic.cost_weight": 1.0},
    "P_follow10": {"PathFollowCritic.cost_weight": 10.0},
    "P_align7": {"PathAlignCritic.cost_weight": 7.0},
    "P_angle5": {"PathAngleCritic.cost_weight": 5.0},
    "P_cost2": {"CostCritic.cost_weight": 2.0},
    # 12-03 A4 원인 가르기(docs/mppi_a4_criteria_2026-12-03.md): e = 회전 noise 폭, d = 14~57°에서 약한 방향 점수
    "E_wz02": {"wz_std": 0.2},
    "P_a035w3": {"PathAngleCritic.max_angle_to_furthest": 0.35, "PathAngleCritic.cost_weight": 3.0},
    # 12-03 0b-6 (나) 회전 늦추기(docs/mppi_0b6_time_rule_2026-12-03.md 5절): RotationShim 제자리 회전 속도
    "N04": {"rotate_to_heading_angular_vel": 0.4},
    "N06": {"rotate_to_heading_angular_vel": 0.6},
    # 12-03 0b-6 (가) 지연 보상(docs/mppi_delay_comp_design_2026-12-03.md): TimingShim → DelayCompShim → MPPI
    "G": {"timed_controller": DELAY_COMP, "inner_controller": MPPI_PLUGIN,
          "delay_comp_enabled": True, "delay_comp_delay_s": 0.055, "delay_comp_tau_s": 0.065,
          "delay_comp_use_stamp_age": True,
          # 시뮬 Nav2 로그 수준이 warn이라 요약 줄이 남게
          "summary_level": "warn"},
    # G 위에 겹치는 민감도 변형(d · τ ±20 %)
    "d044": {"delay_comp_delay_s": 0.044},
    "d066": {"delay_comp_delay_s": 0.066},
    "t052": {"delay_comp_tau_s": 0.052},
    "t078": {"delay_comp_tau_s": 0.078},
    # 12-04 넘김 정착(docs/mppi_settle_design_2026-12-04.md): G 위에 겹친다(G+settle). 값은 설계 기본값
    "settle": {"delay_comp_settle_enabled": True},
    # 12-09 MPPI v2(docs/mppi_v2_criteria_2026-12-09.md): G+settle 위에 하나씩 겹친다
    "A1": {"max_angular_accel": 3.2},  # RotationShim 회전 가속(RPP와 같게)
    "A2_40": {"time_steps": 40},  # 내다보는 단계 2.0 s
    "A2_30": {"time_steps": 30},  # 내다보는 단계 1.5 s
    # Path 계열 critic 가운데 문턱이 0.25인 둘(PathFollow는 0.5라 그대로)
    "A2p": {"PathAlignCritic.threshold_to_consider": 0.10, "PathAngleCritic.threshold_to_consider": 0.10},
    # DelayCompShim 도착 단계(기준 문서 8절). 수치는 코드 기본값
    "A3": {"delay_comp_arrive_enabled": True},
    # 12-10 A3d(기준 문서 11.5절): RotationShim 풀림 문턱을 걸림 문턱(0.25)보다 작게
    "d": {"angular_disengage_threshold": 0.15},
    # 12-10 A3e · A3f(기준 문서 11.6절): 풀림 문턱 0.20, 그 위에 회전 가속 RPP와 같게
    "e": {"angular_disengage_threshold": 0.20},
    "f": {"max_angular_accel": 3.2},
    # V1b(기준 문서 10절, 사용자 결정): RotationShim 넘김 각도 넓히기 + 회전 가속 RPP와 같게
    "V1b": {"angular_dist_threshold": 0.5, "max_angular_accel": 3.2},
    # 12-10 A3g(실물 블록 FollowPathMPPI_G_settle_A3_e_f_g와 같은 값): RotationShim 걸림 문턱 0.25 → 0.5
    "g": {"angular_dist_threshold": 0.5},
    # 12-11 A3h(docs/mppi_a3h_criteria_2026-12-11.md): 장애물 옆 감속 줄이기
    "h1": {"CostCritic.cost_weight": 0.5},
    "h2": {},  # controller 값은 그대로, local costmap만 바꾼다(COSTMAP_CANDIDATES)
}

# 후보 가운데 costmap을 바꾸는 것. costmap은 로봇마다 하나라 같은 파일의 모든 controller(RPP 포함)가 함께 본다.
# 그래서 이 후보는 혼자 한 파일에만 넣는다(render가 막는다)
COSTMAP_CANDIDATES = {
    # local 팽창을 몸 경계(inscribed 0.040)에서 3 cm 안만 비싸게(팀원 회피 코드의 min(clearance, 0.03), 12-11 19시 사용자 지시):
    # 기울기 3.0 → ceil(ln 20 / 0.03) = 100, 반지름 0.15 → ceil(외접 0.0845 / 0.0125) · 0.0125 = 0.0875(외접 거리 비용 2 ≥ 1이라
    # CostCritic이 몸이 닿을 수 있는 자세를 모두 발자국 검사한다). 계산과 표는
    # results/2026-12-11/mppi_a3h/scripts/gap_cost_table.py, 기준 docs/mppi_a3h_criteria_2026-12-11.md 3절
    "h2": {"local_costmap": {"inflation_layer": {"cost_scaling_factor": 100.0, "inflation_radius": 0.0875}}},
}


def controller_name(spec: str) -> str:
    return "FollowPathMPPI_" + spec.replace("+", "_")


def block_for(base: dict, spec: str) -> dict:
    block = copy.deepcopy(base)
    if block["primary_controller"] != MPPI_PLUGIN:
        raise ValueError(f"FollowPathMPPI must wrap {MPPI_PLUGIN}")
    block.update(L1, primary_controller=TIMING_SHIM, timed_controller=MPPI_PLUGIN,
                 vx_max=VX_MAX, **TIMING)
    for part in spec.split("+"):
        if part not in CANDIDATES:
            raise ValueError(f"unknown candidate {part!r}; known: {', '.join(CANDIDATES)}")
        for key, value in CANDIDATES[part].items():
            if "." in key:
                critic, name = key.split(".", 1)
                if critic not in block:
                    raise ValueError(f"{part}: critic {critic} is not in FollowPathMPPI")
                block[critic][name] = value
            else:
                block[key] = value
    return block


def costmap_parts(spec: str) -> list[str]:
    return [part for part in spec.split("+") if part in COSTMAP_CANDIDATES]


def render(specs: list[str]) -> str:
    server = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["controller_server"][
        "ros__parameters"]
    names = [controller_name(s) for s in specs]
    if len(set(names)) != len(names):
        raise ValueError("candidate ids repeat")
    costmaps = {tuple(costmap_parts(s)) for s in specs}
    if len(costmaps) > 1 or any(len(c) > 1 for c in costmaps):
        raise ValueError("a costmap candidate must be alone in its file (the costmap is shared): "
                         + ", ".join(specs))
    body = {"controller_plugins": [*server["controller_plugins"], *names]}
    for spec, name in zip(specs, names, strict=True):
        body[name] = block_for(server["FollowPathMPPI"], spec)
    head = (f"# MPPI 튜닝 후보 {', '.join(specs)}. tools/nav_bench/mppi_tune.py가 만든다. 손으로 고치지 않는다\n")
    data = {"controller_server": {"ros__parameters": body}}
    for part in next(iter(costmaps)):
        head += f"# {part}: costmap 값도 바꾼다. 이 파일로 띄운 판은 모든 controller(RPP 포함)가 바뀐 costmap을 본다\n"
        for costmap, params in COSTMAP_CANDIDATES[part].items():
            data[costmap] = {costmap: {"ros__parameters": copy.deepcopy(params)}}
    return head + yaml.safe_dump(data, sort_keys=False, allow_unicode=True)


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) < 2:
        print(__doc__, file=sys.stderr)
        return 2
    out = Path(args[0])
    out.write_text(render(args[1:]), encoding="utf-8")
    print(out, file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
