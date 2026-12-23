"""다가오면 멈춤(closing_guard): pode_nav_params.with_closing_guard가 앞으로 가는 controller와
진행 검사만 가장 바깥에서 감싸는지 본다. ROS 없이 돈다(results/2026-12-23/closing_guard 2.1)."""
import copy
import importlib.util
import sys
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
ROOT = PKG.parents[1]


def _module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


owners = _module("pode_nav_params", PKG / "launch" / "pode_nav_params.py")
USER = yaml.safe_load((PKG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
AVOIDANCE = yaml.safe_load((ROOT / "pode" / "pode_avoidance" / "params" / "avoidance.yaml")
                           .read_text(encoding="utf-8"))
WALL = yaml.safe_load((ROOT / "pode" / "pode_follow_wall" / "params" / "cleaner_follow_wall.yaml")
                      .read_text(encoding="utf-8"))
SHIM = "pode_closing_guard::ClosingGuardShim"
CHECKER = "pode_closing_guard::GuardProgressChecker"
RPP = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
FORWARD = ["FollowPath", "FollowPathThrough", "FollowPathGoal"]


def _params():
    return owners.with_avoidance(copy.deepcopy(USER), copy.deepcopy(AVOIDANCE))


def _controllers(data):
    return data["controller_server"]["ros__parameters"]


@pytest.mark.parametrize("text", ["", "0", "off", "OFF", " off "])
def test_the_off_values_mean_off(text):
    assert owners.closing_guard_mode(text) is None


@pytest.mark.parametrize("text", ["stop", "dodge", "Stop"])
def test_stop_and_dodge_are_the_modes(text):
    assert owners.closing_guard_mode(text) == text.lower()


@pytest.mark.parametrize("text", ["1", "on", "true", "false", "yes", "stop,dodge", "halt"])
def test_any_other_value_is_refused(text):
    with pytest.raises(ValueError, match="closing_guard must be one of off, stop, dodge"):
        owners.closing_guard_mode(text)


def test_off_changes_nothing():
    data = _params()
    before = copy.deepcopy(data)
    assert owners.with_closing_guard(data, None) == before
    assert yaml.safe_dump(data, sort_keys=False) == yaml.safe_dump(before, sort_keys=False)


def test_a_mode_that_is_not_stop_or_dodge_is_refused():
    with pytest.raises(ValueError, match="closing_guard mode"):
        owners.with_closing_guard(_params(), "off")


@pytest.mark.parametrize("mode", ["stop", "dodge"])
def test_the_forward_controllers_and_the_progress_checker_are_wrapped_and_nothing_else(mode):
    before = _params()
    after = owners.with_closing_guard(copy.deepcopy(before), mode)
    b, a = _controllers(before), _controllers(after)
    assert owners.closing_guard_targets(before) == FORWARD
    for name in FORWARD:
        inner = b[name].pop("plugin")
        assert a[name].pop("plugin") == SHIM
        assert a[name].pop("closing_guard_inner_controller") == inner
        assert a[name].pop("closing_guard_mode") == mode
    assert a["FollowPathReverse"]["plugin"] == RPP
    checker = b["progress_checker"].pop("plugin")
    assert a["progress_checker"].pop("plugin") == CHECKER
    assert a["progress_checker"].pop("closing_guard_inner_progress_checker") == checker
    assert after == before  # 안쪽 값 · 다른 controller · 다른 노드는 그대로


def test_the_shim_is_outside_the_center_shim():
    data = owners.with_rpp_center(_params())
    owners.with_closing_guard(data, "stop")
    for name in ("FollowPath", "FollowPathThrough"):
        block = _controllers(data)[name]
        assert block["plugin"] == SHIM
        assert block["closing_guard_inner_controller"] == "pode_rpp_center::CenterShim"
        assert block["center_inner_controller"] == RPP


def test_follow_wall_rl_and_unlisted_blocks_are_left_alone():
    data = owners.with_follow_wall(_params(), WALL)
    controllers = _controllers(data)
    controllers["FollowPathRL"] = {"plugin": "nav2_rotation_shim_controller::RotationShimController",
                                   "primary_controller": "pode_rl_controller::FollowPathRL"}
    controllers["FollowPathRLBare"] = {"plugin": "pode_rl_controller::FollowPathRL"}
    controllers["controller_plugins"] = [*controllers["controller_plugins"],
                                         "FollowPathRL", "FollowPathRLBare"]
    before = copy.deepcopy(data)
    owners.with_closing_guard(data, "dodge")
    for name in ("FollowWall", "FollowPathRL", "FollowPathRLBare", "FollowPathReverse",
                 "FollowPathMPPI"):  # FollowPathMPPI는 controller_plugins에 없다
        assert controllers[name] == _controllers(before)[name]


def test_wrapping_twice_does_not_wrap_the_shim_in_itself():
    once = owners.with_closing_guard(_params(), "stop")
    twice = owners.with_closing_guard(copy.deepcopy(once), "stop")
    assert twice == once
    assert owners.closing_guard_targets(once) == []


def test_the_real_demo_a3g_block_and_the_pose_progress_checker_are_wrapped(tmp_path):
    sys.path.insert(0, str(ROOT / "tools" / "real_pode"))
    try:
        import make_params
    finally:
        sys.path.pop(0)
    nav2, avoid = make_params.write_params(0.12, tmp_path, nav_ctl="a3g", progress_s="3")
    data = owners.with_avoidance(yaml.safe_load(nav2.read_text("utf-8")),
                                 yaml.safe_load(avoid.read_text("utf-8")))
    owners.with_rpp_center(data)
    before = copy.deepcopy(data)
    assert "FollowPathMPPI_G_settle_A3_e_f_g" in owners.closing_guard_targets(data)
    owners.with_closing_guard(data, "dodge")
    a3g = _controllers(data)["FollowPathMPPI_G_settle_A3_e_f_g"]
    assert a3g["plugin"] == SHIM
    assert a3g["closing_guard_inner_controller"] == (
        _controllers(before)["FollowPathMPPI_G_settle_A3_e_f_g"]["plugin"])
    checker = _controllers(data)["progress_checker"]
    assert checker["plugin"] == CHECKER
    assert checker["closing_guard_inner_progress_checker"] == "nav2_controller::PoseProgressChecker"
    assert checker["movement_time_allowance"] == 3.0  # 안쪽 검사의 값은 같은 블록에 그대로
