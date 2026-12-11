"""사람 모형 · 카트 Gazebo 판의 장면 · 칸 · 판 수 · 차례(docs/person_model_gz_criteria_2026-12-10.md 2 · 3절).
순수 파이썬: run_person_gz.sh(--dry-run 포함), person_run.py, person_judge.py가 같이 쓴다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

# ---- 물체 크기(1절) ----
PERSON_R, PERSON_H = 0.04, 0.25
# 카트: 길에 가로 0.12 m, 길 방향 0.10 m (d2 길은 x 방향이라 x 0.10, y 0.12)
CART_ALONG, CART_ACROSS, CART_H = 0.10, 0.12, 0.25

# ---- 다리 ----
NAV_GOAL, FOLLOW_PATH = "nav_goal", "follow_path"
LEG_SHORT = {NAV_GOAL: "nav", FOLLOW_PATH: "fp"}

# ---- 장면 움직임 ----
STAND, LEAVE, REMOVE, VISION_CUT = "stand", "leave", "remove", "vision_cut"
LEAVE_AFTER_S, LEAVE_MPS, LEAVE_TO = 1.5, 0.15, (1.00, 0.70)
REMOVE_AFTER_S = 20.0
CUT_AFTER_S = 1.0

D2_START, D2_GOAL = (0.20, 0.40, 0.0), (1.70, 0.40, 0.0)
V7_START, V7_GOAL = (0.49, 0.625, math.radians(110.0)), (1.645, 0.55, 0.0)

# ---- 컨트롤러 ----
RPP, MPPI = "rpp", "mppi"
MPPI_CONTROLLER = "FollowPathMPPI_G_settle_A3_e_f"
MPPI_OVERRIDES = "sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml"
# exp/mppi-v2-2026-12-09 v2_chain.sh와 같은 값(그 브랜치 one_pode 인자)
MPPI_CMD_RESPONSE = "v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"
MPPI_ANGULAR_ACCEL = "20"
MPPI_ODOM_HZ = "30"


@dataclass(frozen=True)
class Scene:
    name: str
    layout: str
    legs: tuple[str, ...]
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    target_id: str
    obj: str | None  # person, cart, 없음
    obj_xy: tuple[float, float] | None
    motion: str = STAND
    vision: bool = True  # vision_detections
    watch: bool = True  # fsm_person_watch
    spawn_node: str = "W_Q"  # launch start(지도 지점). 판마다 start로 옮긴다

    @property
    def route(self) -> list[tuple[float, float]]:
        return [self.start[:2], self.goal[:2]]


def _d2(name, legs=(NAV_GOAL,), obj="person", motion=STAND, **kw) -> Scene:
    return Scene(name, "d2", legs, D2_START, D2_GOAL, "person_goal", obj,
                 (1.00, 0.40) if obj else None, motion, **kw)


SCENES = {s.name: s for s in [
    _d2("base", legs=(NAV_GOAL, FOLLOW_PATH), obj=None),
    _d2("p_leave", motion=LEAVE),
    _d2("p_stay"),
    _d2("cart", obj="cart"),
    _d2("p_stay_fp", legs=(FOLLOW_PATH,)),
    Scene("p_noroom", "v7", (NAV_GOAL,), V7_START, V7_GOAL, "M_E", "person", (1.10, 0.58),
          REMOVE, spawn_node="O_IN"),
    _d2("v_cut", motion=VISION_CUT),
    _d2("base_voff", legs=(NAV_GOAL, FOLLOW_PATH), obj=None, vision=False),
    _d2("v_off_fp", legs=(FOLLOW_PATH,), vision=False),
    _d2("v_off", vision=False),
    _d2("ref_off", watch=False),
]}

# 3절 표: 장면 -> 컨트롤러마다(다리마다) 판 수. 차례도 3절
TRIALS = {"base": 3, "p_leave": 10, "p_stay": 10, "cart": 10, "p_stay_fp": 5, "p_noroom": 3,
          "v_cut": 3, "base_voff": 3, "v_off_fp": 5, "v_off": 3, "ref_off": 3}
ORDER = ["base", "p_leave", "p_stay", "cart", "p_stay_fp", "p_noroom", "v_cut", "base_voff",
         "v_off_fp", "v_off", "ref_off"]


@dataclass(frozen=True)
class Cell:
    scene: Scene
    leg: str
    ctl: str
    trials: int
    cut_lidar_resume: bool | None = None  # fsm_person_cut_lidar_resume. None = launch 기본값(true)

    @property
    def id(self) -> str:
        if len(self.scene.legs) > 1:
            return f"{self.scene.name}_{LEG_SHORT[self.leg]}_{self.ctl}"
        return f"{self.scene.name}_{self.ctl}"


def cells() -> list[Cell]:
    out = []
    for name in ORDER:
        scene = SCENES[name]
        for leg in scene.legs:
            for ctl in (RPP, MPPI):
                out.append(Cell(scene, leg, ctl, TRIALS[name]))
    return out


def cell_by_id(cid: str) -> Cell:
    for c in cells():
        if c.id == cid:
            return c
    raise KeyError(f"unknown cell {cid!r}")


def base_cell_id(ctl: str) -> str:
    """G3 · G7의 base 평균: 같은 컨트롤러의 nav_goal base 칸."""
    return f"base_nav_{ctl}"


def launch_args(cell: Cell, mppi_overrides: str = "") -> list[str]:
    s = cell.scene
    args = [f"layout:={s.layout}", f"start:={s.spawn_node}", "gui:=false", "rviz:=false",
            f"fsm_person_watch:={'true' if s.watch else 'false'}",
            f"fsm_person_resume_straight:={'true' if s.watch else 'false'}",
            f"vision_detections:={'true' if s.vision else 'false'}",
            "lidar_near_filter:=true"]
    if cell.cut_lidar_resume is not None:
        args.append(f"fsm_person_cut_lidar_resume:={'true' if cell.cut_lidar_resume else 'false'}")
    if cell.ctl == MPPI:
        if not mppi_overrides:
            raise ValueError(f"{cell.id}: MPPI cell needs --mppi-overrides")
        args += [f"nav_overrides:={mppi_overrides}", "mppi_auto:=false",
                 f"cmd_response:={MPPI_CMD_RESPONSE}",
                 f"sim_angular_accel:={MPPI_ANGULAR_ACCEL}", f"sim_odom_hz:={MPPI_ODOM_HZ}",
                 f"fsm_controller_id:={MPPI_CONTROLLER}"]
    return args


def obj_shape(kind: str | None):
    """(모양, 크기). person은 원기둥(r, h), cart는 상자(x, y, h)."""
    if kind == "person":
        return "cylinder", [PERSON_R, PERSON_H]
    if kind == "cart":
        return "box", [CART_ALONG, CART_ACROSS, CART_H]
    return None, None


def main(argv=None) -> int:
    """칸 목록(셸이 읽는다): 줄마다 '칸 판수 장면 다리 컨트롤러 인자...'."""
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--mppi-overrides", default="")
    ap.add_argument("--only", nargs="*", default=[])
    args = ap.parse_args(argv)
    for c in cells():
        if args.only and c.id not in args.only and c.scene.name not in args.only:
            continue
        print(c.id, c.trials, c.scene.name, c.leg, c.ctl,
              " ".join(launch_args(c, args.mppi_overrides)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
