"""A3g + NavFn / Smac 2D 실행 틀 시험(ROS 없이). 실행: python3 test_harness.py (또는 pytest)"""
import sys
import tempfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_a3g_scenes as ms  # noqa: E402
import make_overrides as mo  # noqa: E402

SCENES = HERE.parent / "scenes"
OVR = HERE.parent / "overrides"
PLAN = HERE.parent / "plan.txt"


def test_overrides_are_the_real_switch_copies():
    assert mo.main(["--check"]) == 0


def test_the_two_settings_differ_only_in_the_planner_block():
    a = yaml.safe_load((OVR / "a3g_navfn.yaml").read_text(encoding="utf-8"))
    b = yaml.safe_load((OVR / "a3g_smac2d.yaml").read_text(encoding="utf-8"))
    assert a["controller_server"] == b["controller_server"]
    assert a["controller_server"]["ros__parameters"]["controller_plugins"][-1] == mo.A3G
    assert a["planner_server"]["ros__parameters"]["GridBased"]["plugin"] == "nav2_navfn_planner::NavfnPlanner"
    assert b["planner_server"]["ros__parameters"]["GridBased"]["plugin"] == "nav2_smac_planner::SmacPlanner2D"


def test_scenes_are_the_generated_copies_and_change_only_three_keys():
    with tempfile.TemporaryDirectory() as d:
        old = ms.OUT
        ms.OUT = Path(d)
        try:
            ms.main()
        finally:
            ms.OUT = old
        for f in sorted(Path(d).glob("*.yaml")):
            assert f.read_text(encoding="utf-8") == (SCENES / f.name).read_text(encoding="utf-8"), f.name
    for name in ms.SMAC_SCENES:
        src = yaml.safe_load((ms.SMAC_DIR / f"{name}.yaml").read_text(encoding="utf-8"))
        got = yaml.safe_load((SCENES / f"{name}.yaml").read_text(encoding="utf-8"))
        assert got["controllers"] == [mo.A3G] and got["back_controller"] == "FollowPathGoal"
        for k in ms.DROPPED:
            src.pop(k, None)
        rest = {k: v for k, v in got.items() if k not in ("controllers", "back_controller")}
        assert rest == {k: v for k, v in src.items() if k != "controllers"}, name
    src = yaml.safe_load(ms.TB_SCENE.read_text(encoding="utf-8"))
    got = yaml.safe_load((SCENES / "tb_drop.yaml").read_text(encoding="utf-8"))
    assert got["controllers"] == [mo.A3G]
    assert {k: v for k, v in got.items() if k != "controllers"} == {
        k: v for k, v in src.items() if k != "controllers"}


def test_the_plan_has_each_scene_twice_and_alternates_the_first_setting():
    rows = [ln.split()[0] for ln in PLAN.read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.startswith("#")]
    order = ["e3q2_cart_aisle", "me_q2", "e3q2_cart_side", "oo_oi", "oi_me", "tb_drop"]
    assert len(rows) == 12
    for i, scene in enumerate(order):
        pair = rows[2 * i: 2 * i + 2]
        first = "smac2d" if i % 2 == 0 else "navfn"
        second = "navfn" if first == "smac2d" else "smac2d"
        assert pair == [f"{scene}__{first}", f"{scene}__{second}"], pair
    for ln in PLAN.read_text(encoding="utf-8").splitlines():
        if ln.strip() and not ln.startswith("#"):
            cell, cfg, scen, ctl, reps, ovr = ln.split()
            setting = cell.split("__")[1]
            assert cfg.endswith(f"/scenes/{scen}.yaml") and ctl == f'"{mo.A3G}"' and reps == "5"
            assert ovr.endswith(f"/overrides/a3g_{setting}.yaml")


if __name__ == "__main__":
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
    print(f"{n} passed")
