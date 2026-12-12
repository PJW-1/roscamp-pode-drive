#!/usr/bin/env python3
"""A3g + NavFn / Smac 2D Gazebo 장면 여섯을 만든다(results/2026-12-12/a3g_smac2d/scenes). 읽기만 하고 덮어쓴다.
  python3 make_a3g_scenes.py
- smac2d 장면 다섯: results/2026-12-10/smac2d/gz/scenes/<이름>.yaml(exp/smac2d-2026-12-10)에서 controllers만 A3g로,
  돌아가기 controller(back_controller)를 RPP(FollowPathGoal)로 두고, 이 벤치에 없는 기록 키 둘(record_kept,
  record_costmap)을 뺀다. 나머지(출발 · goal · 장애물 · 판정 값 · static_always)는 그대로다.
- tb_drop: results/2026-12-12/turn_band/scenes/tb_drop.yaml(feat/turn-band-shim-2026-12-12)에서 controllers만 A3g 하나로.
"""
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
OUT = HERE.parent / "scenes"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
SMAC_SCENES = ("e3q2_cart_aisle", "me_q2", "e3q2_cart_side", "oo_oi", "oi_me")
SMAC_DIR = REPO / "results" / "2026-12-10" / "smac2d" / "gz" / "scenes"
TB_SCENE = REPO / "results" / "2026-12-12" / "turn_band" / "scenes" / "tb_drop.yaml"
DROPPED = ("record_kept", "record_costmap")


def smac_scene(cfg: dict) -> dict:
    out = dict(cfg)
    out["controllers"] = [A3G]
    out["back_controller"] = "FollowPathGoal"
    for k in DROPPED:
        out.pop(k, None)
    return out


def tb_scene(cfg: dict) -> dict:
    out = dict(cfg)
    out["controllers"] = [A3G]
    return out


def write(path: Path, head: str, cfg: dict) -> None:
    text = head + yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True)
    path.write_text(text, encoding="utf-8", newline="\n")


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    for name in SMAC_SCENES:
        cfg = yaml.safe_load((SMAC_DIR / f"{name}.yaml").read_text(encoding="utf-8"))
        head = (f"# A3g + NavFn / Smac 2D Gazebo(12-12 창 3) 장면. exp/smac2d-2026-12-10 results/2026-12-10/smac2d/gz/scenes/{name}.yaml에서\n"
                "# controllers만 A3g로, 돌아가기 controller(back_controller)를 RPP로 두고, 이 벤치에 없는 기록 키 둘(record_kept, record_costmap)을 뺐다.\n"
                "# 나머지 값(출발 · goal · 장애물 · 판정 값 · static_always)은 그대로다. make_a3g_scenes.py가 만든다. 고치지 말고 다시 만든다\n")
        write(OUT / f"{name}.yaml", head, smac_scene(cfg))
    cfg = yaml.safe_load(TB_SCENE.read_text(encoding="utf-8"))
    head = ("# A3g + NavFn / Smac 2D Gazebo(12-12 창 3) 장면. feat/turn-band-shim-2026-12-12 results/2026-12-12/turn_band/scenes/tb_drop.yaml에서\n"
            "# controllers만 A3g 하나로 줄였다(그 판은 A3g와 TB). 나머지 값은 그대로다. make_a3g_scenes.py가 만든다. 고치지 말고 다시 만든다\n")
    write(OUT / "tb_drop.yaml", head, tb_scene(cfg))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
