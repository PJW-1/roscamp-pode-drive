"""네 계열 비교(results/2026-12-11/nav_families)의 nav_overrides.

다섯 controller가 다 있고, DWB는 Nav2 기본 critic 일곱과 우리 한계,
자르는 코드가 없는 DWB · A3g의 속도가 단일 출처보다 크지 않고, 시뮬 설정이 받아들인다.
"""
from pathlib import Path

import pytest
import yaml

launch = pytest.importorskip("launch")
pytest.importorskip("launch.actions")  # ROS가 없으면 launch 폴더가 빈 패키지로 잡힌다
from fleet_gz_sim import launch_parts  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
NAV = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
SPEED_FILE = REPO / "pode" / "pode_nav_config" / "params" / "nav_speed.yaml"
AVOIDANCE = REPO / "pode" / "pode_avoidance" / "params" / "avoidance.yaml"
FAMILIES = REPO / "sim" / "fleet_gz_sim" / "nav_overrides" / "nav_families.yaml"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
NAV2_DEFAULT_CRITICS = {"RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign",
                        "PathDist", "GoalDist"}


def _controllers(data: dict) -> dict:
    return data["controller_server"]["ros__parameters"]


def _families() -> dict:
    return yaml.safe_load(FAMILIES.read_text(encoding="utf-8"))


def test_families_file_lists_the_five_compared_controllers_after_the_fixed_four():
    plugins = _controllers(_families())["controller_plugins"]
    assert plugins[:4] == list(launch_parts.CONTROLLERS)
    assert plugins[4:] == ["FollowPathDWB", A3G, "FollowPathRL", "FollowPathRLShim"]


def test_dwb_uses_the_nav2_default_critics_and_our_limits():
    dwb = _controllers(_families())["FollowPathDWB"]
    top = launch_parts.nav_speed_mps(SPEED_FILE)
    assert dwb["plugin"] == "dwb_core::DWBLocalPlanner"
    assert set(dwb["critics"]) == NAV2_DEFAULT_CRITICS and len(dwb["critics"]) == 7
    assert dwb["max_vel_x"] <= top and dwb["max_speed_xy"] <= top
    assert dwb["min_vel_x"] == 0.0  # 후진 없음(RPP allow_reversing false)
    assert dwb["max_vel_y"] == 0.0 and dwb["acc_lim_y"] == 0.0  # 차동 구동
    assert dwb["max_vel_theta"] == pytest.approx(1.0)
    assert dwb["acc_lim_x"] == pytest.approx(2.0) and dwb["decel_lim_x"] == pytest.approx(-2.0)
    assert dwb["acc_lim_theta"] == pytest.approx(3.2)
    assert dwb["decel_lim_theta"] == pytest.approx(-3.2)


def test_dwb_rotate_to_goal_window_does_not_stop_driving_outside_the_goal_checker():
    """RotateToGoal은 goal에서 xy_goal_tolerance 안이고 속도가 trans_stopped_velocity 이하면
    직진을 막는다. 창이 goal checker보다 넓거나 문턱이 최고 속도 이상이면
    goal 밖에서 제자리 회전만 하게 된다."""
    data = yaml.safe_load(NAV.read_text(encoding="utf-8"))
    checker = _controllers(data)["general_goal_checker"]["xy_goal_tolerance"]
    dwb = _controllers(_families())["FollowPathDWB"]
    assert dwb["xy_goal_tolerance"] <= checker
    assert dwb["trans_stopped_velocity"] < dwb["max_vel_x"]


def test_a3g_speed_is_not_above_the_single_source():
    a3g = _controllers(_families())[A3G]
    assert a3g["vx_max"] <= launch_parts.nav_speed_mps(SPEED_FILE)
    assert a3g["primary_controller"] == "pode_timing_shim::TimingShim"
    assert a3g["timed_controller"] == "pode_delay_comp::DelayCompShim"
    assert a3g["angular_dist_threshold"] == pytest.approx(0.5)  # A3g = A3f + 문턱 0.5


def test_sim_params_accept_the_families_file_and_cap_rl_and_keep_the_default_controller(tmp_path):
    out = launch_parts.sim_nav_params(NAV, tmp_path / "nav2_sim.yaml", avoidance=AVOIDANCE,
                                      max_speed=0.12, overrides=_families(), auto_mppi=False)
    sim = _controllers(yaml.safe_load(out.read_text(encoding="utf-8")))
    assert sim["controller_plugins"] == _controllers(_families())["controller_plugins"]
    assert sim["FollowPathRL"]["max_linear_vel"] == pytest.approx(0.12)
    assert sim["FollowPathRLShim"]["max_linear_vel"] == pytest.approx(0.12)
    # 기본 Nav2 goal controller(RPP)와 충돌 검사는 그대로
    goal = yaml.safe_load(AVOIDANCE.read_text(encoding="utf-8"))["follow_path_goal"]
    assert sim["FollowPathGoal"]["plugin"] == goal["plugin"]
    assert sim["FollowPathGoal"]["use_collision_detection"] is True


def test_real_nav2_params_do_not_list_the_compared_controllers():
    plugins = _controllers(yaml.safe_load(NAV.read_text(encoding="utf-8")))["controller_plugins"]
    assert not {"FollowPathDWB", A3G, "FollowPathRL", "FollowPathRLShim"} & set(plugins)
