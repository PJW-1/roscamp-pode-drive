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
}
# 12-03 0b-9 ① RotationShim 없는 사슬(docs/mppi_noshim_criteria_2026-12-03.md 2절): TimingShim이 맨 바깥이 되고
# RotationShim만 읽는 키를 지운다. L1_noshim은 같은 사슬에서 지연 보상만 끈다
DROP = object()
ROTATION_SHIM_KEYS = ("primary_controller", "angular_dist_threshold", "forward_sampling_distance",
                      "rotate_to_heading_angular_vel", "max_angular_accel", "simulate_ahead_time",
                      "rotate_to_goal_heading")
NO_SHIM = {"plugin": TIMING_SHIM, **dict.fromkeys(ROTATION_SHIM_KEYS, DROP)}
CANDIDATES["G_noshim"] = {**CANDIDATES["G"], **NO_SHIM}
CANDIDATES["L1_noshim"] = {**CANDIDATES["G"], "delay_comp_enabled": False, **NO_SHIM}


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
            elif value is DROP:
                block.pop(key, None)
            else:
                block[key] = value
    return block


def render(specs: list[str]) -> str:
    server = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["controller_server"][
        "ros__parameters"]
    names = [controller_name(s) for s in specs]
    if len(set(names)) != len(names):
        raise ValueError("candidate ids repeat")
    body = {"controller_plugins": [*server["controller_plugins"], *names]}
    for spec, name in zip(specs, names, strict=True):
        body[name] = block_for(server["FollowPathMPPI"], spec)
    head = (f"# MPPI 튜닝 후보 {', '.join(specs)}. tools/nav_bench/mppi_tune.py가 만든다. 손으로 고치지 않는다\n")
    return head + yaml.safe_dump({"controller_server": {"ros__parameters": body}},
                                 sort_keys=False, allow_unicode=True)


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
