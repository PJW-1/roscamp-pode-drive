"""시연 묶음(12-14) 고르기: NAV_CTL · NAV_PLANNER · LOCAL_INFLATION(start.sh)과 make_params.py.

모두 기본 꺼짐이다. 비우면 만든 파일이 지금(main)과 바이트까지 같고, 하나를 고르면 그 키만 바뀐다. ROS 없이 돈다.
"""
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "tools" / "real_pode"
BLOCKS_SRC = ROOT / "pode" / "pode_nav_config" / "params" / "nav_ctl_blocks.yaml"
sys.path.insert(0, str(KIT))

A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
A3H1 = "FollowPathMPPI_G_settle_A3_e_f_g_h1"
TB = "FollowPathMPPI_G_settle_A3_e_f_g_tb"  # 감속 회전 20° 2제곱(사용자 12-13 15:40), 시뮬 블록과 같은 이름
# TB 블록이 A3g와 다른 키 전부(사용자 12-13 15:40). 나머지 TB 숫자는 플러그인 기본값을 실수로 적는다
TB_DIFF = {
    ("angular_dist_threshold",): 1.309,
    ("primary_controller",): "pode_turn_band::TurnBandShim",
    ("turn_band_inner_controller",): "pode_timing_shim::TimingShim",
    ("turn_band_enabled",): True,
    ("turn_band_min_deg",): 20.0,
    ("turn_band_shape",): 2.0,
    ("turn_band_max_deg",): 75.0,
    ("turn_band_v_max",): 0.12,
    ("turn_band_v_min",): 0.03,
    ("turn_band_w",): 1.0,
    ("turn_band_check_s",): 1.0,
}
CTL = ("controller_server", "ros__parameters")
LOCAL_INFL = ("local_costmap", "local_costmap", "ros__parameters", "inflation_layer")


def _mp():
    import make_params
    return make_params


def _write(tmp_path, **kw):
    out = tmp_path / "out"
    nav2, avoid = _mp().write_params(0.12, out, **kw)
    return nav2.read_bytes(), avoid.read_bytes()


def _flat(data, prefix=()):
    out = {}
    for key, value in data.items():
        if isinstance(value, dict):
            out.update(_flat(value, prefix + (key,)))
        else:
            out[prefix + (key,)] = value
    return out


def _changed(before: bytes, after: bytes) -> dict:
    """두 YAML의 다른 키(잎 경로) -> (전, 후)."""
    a, b = _flat(yaml.safe_load(before)), _flat(yaml.safe_load(after))
    return {k: (a.get(k), b.get(k)) for k in set(a) | set(b) if a.get(k) != b.get(k)}


def _main_pipeline(speed=0.12) -> bytes:
    """main(a3b81e005)의 write_params가 기본값으로 nav2_params.yaml을 만들던 단계 그대로."""
    mp = _mp()
    return mp._converted(mp.find_source(mp.NAV2_REL), mp.NAV2_TARGETS, mp.checked_speed(speed),
                         mp.COLLISION_TARGETS, False).encode("utf-8")


# ---- 기본: 지금과 바이트까지 같다 ----
@pytest.mark.parametrize("kw", [{}, {"nav_ctl": None, "planner": None, "local_inflation": None,
                                     "global_inflation": None},
                                {"nav_ctl": "", "planner": "", "local_inflation": "",
                                 "global_inflation": ""},
                                {"nav_ctl": "rpp"}, {"planner": "navfn"},
                                {"nav_ctl": "rpp", "planner": "navfn"}])
def test_default_choices_write_the_same_bytes_as_main(tmp_path, kw):
    nav2, avoid = _write(tmp_path, **kw)
    base_nav2, base_avoid = _write(tmp_path / "base")
    assert nav2 == _main_pipeline()
    assert nav2 == base_nav2 and avoid == base_avoid


# ---- NAV_CTL: a3g · a3h1 블록을 더하고 그 키만 바뀐다 ----
def _blocks():
    return yaml.safe_load(BLOCKS_SRC.read_text(encoding="utf-8"))[CTL[0]][CTL[1]]


def _alias_tokens(text: str) -> int:
    return sum(isinstance(t, (yaml.AnchorToken, yaml.AliasToken)) for t in yaml.scan(text))


def test_the_block_file_holds_a3g_a3h1_and_tb_only():
    blocks = _blocks()
    assert sorted(blocks) == [A3G, A3H1, TB]
    g = blocks[A3G]
    # 사슬: RotationShim -> TimingShim -> DelayCompShim -> MPPI
    assert g["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    assert g["primary_controller"] == "pode_timing_shim::TimingShim"
    assert g["timed_controller"] == "pode_delay_comp::DelayCompShim"
    assert g["inner_controller"] == "nav2_mppi_controller::MPPIController"
    # 진짜 부딪힘 검사와 몸 모양 검사는 그대로
    assert g["CostCritic"]["consider_footprint"] is True
    assert g["CostCritic"]["collision_cost"] == 1000000.0
    # A3h1은 A3g에서 CostCritic.cost_weight 하나만 다르다
    diff = {k: v for k, v in _flat(blocks[A3H1]).items() if _flat(g).get(k) != v}
    assert diff == {("CostCritic", "cost_weight"): 0.5}
    assert set(_flat(blocks[A3H1])) == set(_flat(g))
    assert g["CostCritic"]["cost_weight"] == 1.0
    # 회전 단계는 남은 각 0.4 rad(23°)에서 MPPI로 넘긴다(12-15 실물 칸 A, results/2026-12-15/rotation).
    # 회전 속도 1.0 rad/s, 시작 문턱 0.5 rad는 그대로
    assert g["angular_disengage_threshold"] == 0.4
    assert g["rotate_to_heading_angular_vel"] == 1.0
    assert g["angular_dist_threshold"] == 0.5


def test_tb_block_is_a3g_with_only_the_turn_band_keys_changed():
    g, tb = _flat(_blocks()[A3G]), _flat(_blocks()[TB])
    diff = {k: v for k, v in tb.items() if g.get(k) != v or type(g.get(k)) is not type(v)}
    assert diff == TB_DIFF  # A3g와 같은 키는 값과 타입이 모두 같다(1 대 1.0도 다름으로 친다)
    assert set(g) <= set(tb)  # A3g 키는 하나도 빠지지 않는다
    # 숫자는 정수가 아닌 실수로(플러그인은 double로 선언한다), 켜기는 bool
    for k, v in TB_DIFF.items():
        assert type(tb[k]) is type(v), k
    # 사슬: RotationShim -> TurnBandShim -> TimingShim -> DelayCompShim -> MPPI
    assert tb[("plugin",)] == "nav2_rotation_shim_controller::RotationShimController"
    assert tb[("timed_controller",)] == "pode_delay_comp::DelayCompShim"
    assert tb[("inner_controller",)] == "nav2_mppi_controller::MPPIController"
    assert "turn_band_knee_deg" not in _blocks()[TB]  # 꺾인 직선은 끔(플러그인 기본 0)


def test_the_block_file_and_the_tb_copy_have_no_yaml_aliases(tmp_path):
    assert _alias_tokens(BLOCKS_SRC.read_text(encoding="utf-8")) == 0  # rcl은 별칭 있는 params 파일을 거절한다
    nav2, _ = _write(tmp_path, nav_ctl="tb")
    assert _alias_tokens(nav2.decode("utf-8")) == 0


# a3h1은 같은 launch에서 A3g와 번갈아 도는 기록 칸이라 두 블록을 다 넣는다(RPP FollowPathGoal도 그대로)
@pytest.mark.parametrize("name, blocks", [("a3g", [A3G]), ("a3h1", [A3G, A3H1]), ("tb", [A3G, TB])])
def test_nav_ctl_adds_only_its_blocks_and_list_entries(tmp_path, name, blocks):
    nav2, avoid = _write(tmp_path, nav_ctl=name)
    base_nav2, base_avoid = _write(tmp_path / "base")
    assert avoid == base_avoid
    changed = _changed(base_nav2, nav2)
    plugins = (*CTL, "controller_plugins")
    old = yaml.safe_load(base_nav2)[CTL[0]][CTL[1]]["controller_plugins"]
    assert "FollowPathGoal" in old
    assert changed.pop(plugins)[1] == old + blocks
    want = {(*CTL, block, *k): v for block in blocks for k, v in _flat(_blocks()[block]).items()}
    assert {k: v[1] for k, v in changed.items()} == want
    assert all(v[0] is None for v in changed.values())  # 새 키뿐, 바뀐 옛 키 없음


# TB 블록을 더해도 a3g · a3h1 사본은 TB 블록이 없던 블록 파일로 만든 것과 바이트까지 같다
@pytest.mark.parametrize("name", ["a3g", "a3h1"])
def test_a3g_and_a3h1_copies_ignore_the_tb_block(tmp_path, name):
    text = BLOCKS_SRC.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)
    start = lines.index(f"    {TB}:\n")
    end = start + 1
    while end < len(lines) and (not lines[end].strip() or lines[end].startswith("      ")):
        end += 1
    old = tmp_path / "old_blocks.yaml"
    old.write_text("".join(lines[:start] + lines[end:]), encoding="utf-8")
    assert TB not in yaml.safe_load(old.read_text(encoding="utf-8"))[CTL[0]][CTL[1]]
    new_nav2, _ = _write(tmp_path / "new", nav_ctl=name)
    old_nav2, _ = _write(tmp_path / "old", nav_ctl=name, blocks_src=old)
    assert new_nav2 == old_nav2


# 띠 속도(turn_band_v_max 0.12)는 MPPI vx_max를 거치지 않고 바로 나간다: --speed를 낮추면 띠가 그보다 빨리 달리므로
# tb는 띠 v_max와 같은 속도에서만 받는다(Codex 12-13 16:1x)
@pytest.mark.parametrize("speed", [0.1, 0.05, 0.119])
def test_tb_refuses_a_speed_other_than_the_band_v_max(tmp_path, speed):
    with pytest.raises(ValueError, match="turn_band_v_max"):
        _mp().write_params(speed, tmp_path / "out", nav_ctl="tb")
    assert not (tmp_path / "out").exists()


def test_tb_at_the_band_speed_keeps_both_vx_max(tmp_path):
    nav2, _ = _mp().write_params(0.12, tmp_path, nav_ctl="tb")
    data = yaml.safe_load(nav2.read_text(encoding="utf-8"))[CTL[0]][CTL[1]]
    assert data[A3G]["vx_max"] == 0.12 and data[TB]["vx_max"] == 0.12
    assert data[TB]["turn_band_v_max"] == 0.12


def test_cli_tb_at_a_lower_speed_exits_2(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.1", "--out",
                          str(tmp_path / "out"), "--nav-ctl", "tb"], capture_output=True, text=True)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "turn_band_v_max" in run.stderr and not (tmp_path / "out").exists()


def test_nav_ctl_vx_max_follows_the_speed(tmp_path):
    nav2, _ = _mp().write_params(0.1, tmp_path, nav_ctl="a3g")
    data = yaml.safe_load(nav2.read_text(encoding="utf-8"))[CTL[0]][CTL[1]]
    assert data[A3G]["vx_max"] == 0.1
    assert data["FollowPath"]["desired_linear_vel"] == 0.1


def test_nav_ctl_keeps_the_source_comments_and_lines(tmp_path):
    nav2, _ = _write(tmp_path, nav_ctl="a3g")
    text = nav2.decode("utf-8")
    base = _main_pipeline().decode("utf-8").splitlines()
    lines = text.splitlines()
    # 옛 줄은 controller_plugins 한 줄만 바뀌고 모두 그대로 남는다
    gone = [line for line in base if line not in lines]
    assert len(gone) == 1 and gone[0].lstrip().startswith("controller_plugins:")


# ---- NAV_PLANNER: smac2d면 GridBased만 SmacPlanner2D로 ----
SMAC2D_WANT = {
    "plugin": "nav2_smac_planner::SmacPlanner2D", "downsample_costmap": False,
    "downsampling_factor": 1, "cost_travel_multiplier": 2.0,
    "use_final_approach_orientation": False, "max_iterations": 1000000,
    "max_on_approach_iterations": 1000, "max_planning_time": 2.0,
    "terminal_checking_interval": 5000,
    "smoother": {"max_iterations": 1000, "w_smooth": 0.3, "w_data": 0.2, "tolerance": 1.0e-10,
                 "do_refinement": True, "refinement_num": 2},
    "tolerance": 0.05, "allow_unknown": True,
}


def test_planner_smac2d_changes_only_the_gridbased_block(tmp_path):
    nav2, avoid = _write(tmp_path, planner="smac2d")
    base_nav2, base_avoid = _write(tmp_path / "base")
    assert avoid == base_avoid
    got, base = yaml.safe_load(nav2), yaml.safe_load(base_nav2)
    assert got["planner_server"]["ros__parameters"]["GridBased"] == SMAC2D_WANT
    # 이름(GridBased)과 목록은 그대로
    assert got["planner_server"]["ros__parameters"]["planner_plugins"] == ["GridBased"]
    del got["planner_server"]["ros__parameters"]["GridBased"]
    del base["planner_server"]["ros__parameters"]["GridBased"]
    assert got == base


# ---- LOCAL_INFLATION: local costmap 팽창 두 키만 ----
@pytest.mark.parametrize("given, factor, radius", [("100,0.0875", 100.0, 0.0875),
                                                   ("3.5,0.2", 3.5, 0.2),
                                                   (" 15 , 0.2 ", 15.0, 0.2)])
def test_local_inflation_changes_only_the_two_local_keys(tmp_path, given, factor, radius):
    nav2, avoid = _write(tmp_path, local_inflation=given)
    base_nav2, base_avoid = _write(tmp_path / "base")
    assert avoid == base_avoid
    assert _changed(base_nav2, nav2) == {
        (*LOCAL_INFL, "cost_scaling_factor"): (3.0, factor),
        (*LOCAL_INFL, "inflation_radius"): (0.15, radius)}


def test_all_three_choices_together(tmp_path):
    nav2, _ = _write(tmp_path, nav_ctl="a3g", planner="smac2d", local_inflation="100,0.0875")
    data = yaml.safe_load(nav2)
    assert data[CTL[0]][CTL[1]]["controller_plugins"][-1] == A3G
    assert data["planner_server"]["ros__parameters"]["GridBased"] == SMAC2D_WANT
    assert data["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"][
        "cost_scaling_factor"] == 100.0


# ---- GLOBAL_INFLATION: global costmap 팽창 두 키만 ----
GLOBAL_INFL = ("global_costmap", "global_costmap", "ros__parameters", "inflation_layer")


@pytest.mark.parametrize("given, factor, radius", [("3,0.25", 3.0, 0.25), ("5,0.3", 5.0, 0.3),
                                                   (" 15 , 0.15 ", 15.0, 0.15)])
def test_global_inflation_changes_only_the_two_global_keys(tmp_path, given, factor, radius):
    nav2, avoid = _write(tmp_path, global_inflation=given)
    base_nav2, base_avoid = _write(tmp_path / "base")
    assert avoid == base_avoid
    want = {(*GLOBAL_INFL, "cost_scaling_factor"): (15.0, factor),
            (*GLOBAL_INFL, "inflation_radius"): (0.15, radius)}
    assert _changed(base_nav2, nav2) == {k: v for k, v in want.items() if v[0] != v[1]}


def test_both_inflations_leave_each_other_alone(tmp_path):
    nav2, _ = _write(tmp_path, local_inflation="100,0.0875", global_inflation="3,0.25")
    only_local, _ = _write(tmp_path / "l", local_inflation="100,0.0875")
    only_global, _ = _write(tmp_path / "g", global_inflation="3,0.25")
    base, _ = _write(tmp_path / "base")
    got = yaml.safe_load(nav2)
    assert got["global_costmap"] == yaml.safe_load(only_global)["global_costmap"]
    assert got["local_costmap"] == yaml.safe_load(only_local)["local_costmap"]
    assert len(_changed(base, nav2)) == 4


@pytest.mark.parametrize("given", [
    "3", "3,0.25,1", "a,b", "-1,0.25", "3,-0.25", "0,0.25", "nan,0.25", "inf,0.25", "3,inf",
    "3,", ",0.25", "1_0,0.25", "3;0.25",
    # 반지름이 global 발자국 내접 반지름(0.066 m)보다 작으면 몸이 막히지 않는다
    "3,0.06", "3,0.065", "3,0",
])
def test_bad_global_inflation_is_refused(tmp_path, given):
    with pytest.raises(ValueError, match="global inflation"):
        _mp().write_params(0.12, tmp_path / "out", global_inflation=given)
    assert not (tmp_path / "out").exists()


def test_global_inflation_floor_is_the_global_footprint_inscribed_radius(tmp_path):
    mp = _mp()
    inscribed, circumscribed = mp.local_footprint_radii(mp.find_source(mp.NAV2_REL), mp.GLOBAL)
    assert inscribed == pytest.approx(0.066)
    assert circumscribed == pytest.approx(math.hypot(0.066, 0.066))
    assert mp.checked_global_inflation(f"3,{inscribed}", inscribed) == (3.0, inscribed)
    # 외접 반지름 아래여도 내접 이상이면 받는다(국소 규칙은 적용하지 않는다)
    assert mp.checked_global_inflation("100,0.07", inscribed) == (100.0, 0.07)
    with pytest.raises(ValueError, match="inscribed"):
        mp.checked_global_inflation(f"3,{inscribed - 0.001}", inscribed)
    # 키를 안 넘기면 예전처럼 local을 읽는다
    assert mp.local_footprint_radii(mp.find_source(mp.NAV2_REL))[0] == pytest.approx(0.040)


@pytest.mark.parametrize("args", [["--global-inflation", "3"], ["--global-inflation", "-1,0.25"],
                                  ["--global-inflation", "3,0.05"]])
def test_cli_refuses_bad_global_inflation(tmp_path, args):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "out"), *args], capture_output=True, text=True)
    assert run.returncode == 2, run.stdout + run.stderr
    assert not (tmp_path / "out").exists()


def test_cli_writes_global_inflation(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path), "--global-inflation", "3,0.25"],
                         capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "global inflation 3,0.25" in run.stdout
    got = yaml.safe_load((tmp_path / "nav2_params.yaml").read_text(encoding="utf-8"))
    assert got["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"][
        "cost_scaling_factor"] == 3.0


# ---- 잘못된 값은 거절한다(아무것도 쓰지 않는다) ----
@pytest.mark.parametrize("kw", [
    {"nav_ctl": "mppi"}, {"nav_ctl": "A3G"}, {"nav_ctl": "a3h2"}, {"nav_ctl": "RPP"},
    {"nav_ctl": "a3g "}, {"nav_ctl": "TB"}, {"nav_ctl": "tb "}, {"nav_ctl": "turnband"},
    {"planner": "lattice"}, {"planner": "NavFn"}, {"planner": "smac"},
    {"local_inflation": "100"}, {"local_inflation": "100,0.1,3"}, {"local_inflation": "a,b"},
    {"local_inflation": "-1,0.1"}, {"local_inflation": "100,-0.1"}, {"local_inflation": "0,0.1"},
    {"local_inflation": "100,0"}, {"local_inflation": "nan,0.1"}, {"local_inflation": "inf,0.1"},
    {"local_inflation": "100,"}, {"local_inflation": ",0.1"}, {"local_inflation": "1_0,0.1"},
    {"local_inflation": "100;0.1"},
    # 반지름이 몸의 외접 반지름(약 0.0845 m)보다 작으면 발자국 검사를 건너뛰는 자리가 생긴다
    {"local_inflation": "100,0.07"}, {"local_inflation": "100,0.084"},
    # 기울기가 너무 커서 외접 거리 비용이 0이 되면 같은 틈이 생긴다(Nav2 비용 식, 정수로 자름)
    {"local_inflation": "1000,0.0875"}, {"local_inflation": "130,0.0875"},
    # 한 번에 시험 controller 하나
    {"nav_ctl": "a3g", "rl_policy": "store_arena_acd3"},
    {"nav_ctl": "tb", "rl_policy": "store_arena_acd3"},
])
def test_bad_choices_are_refused(tmp_path, kw):
    with pytest.raises(ValueError):
        _mp().write_params(0.12, tmp_path / "out", **kw)
    assert not (tmp_path / "out").exists()


def test_local_inflation_floor_is_the_local_footprint_circumscribed_radius():
    mp = _mp()
    inscribed, radius = mp.local_footprint_radii(mp.find_source(mp.NAV2_REL))
    assert radius == pytest.approx(math.hypot(0.076, 0.037))
    assert inscribed == pytest.approx(0.040)  # 앞 변 x = 0.040
    assert mp.checked_local_inflation(f"100,{radius}", inscribed, radius) == (100.0, radius)
    # 외접 거리 비용 int(252 · exp(-k · (외접 - 내접))) >= 1 인 가장 큰 정수 기울기까지 받는다
    k_max = math.floor(math.log(252) / (radius - inscribed))
    assert mp.checked_local_inflation(f"{k_max},0.0875", inscribed, radius)
    with pytest.raises(ValueError, match="circumscribed"):
        mp.checked_local_inflation(f"{k_max + 1},0.0875", inscribed, radius)


def _nav2_with_padding(tmp_path, padding_line):
    text = (ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml").read_text(
        encoding="utf-8")
    old = "      footprint_padding: 0.0\n"
    assert text.count(old) == 1
    path = tmp_path / "nav2_params.yaml"
    path.write_text(text.replace(old, padding_line), encoding="utf-8")
    return path


@pytest.mark.parametrize("line, pad", [("      footprint_padding: 0.01\n", 0.01),
                                       ("", 0.01),  # 키가 없으면 Nav2 기본 0.01
                                       ("      footprint_padding: -0.005\n", -0.005)])
def test_footprint_padding_moves_each_vertex_like_nav2(tmp_path, line, pad):
    # Nav2 padFootprint: 꼭짓점마다 x · y를 부호 쪽으로 padding만큼 민 뒤 반지름을 잰다
    inscribed, radius = _mp().local_footprint_radii(_nav2_with_padding(tmp_path, line))
    assert radius == pytest.approx(math.hypot(0.076 + pad, 0.037 + pad))
    assert inscribed == pytest.approx(0.040 + pad)


def test_refusal_names_a_slope_that_passes():
    mp = _mp()
    inscribed, radius = mp.local_footprint_radii(mp.find_source(mp.NAV2_REL))
    with pytest.raises(ValueError) as err:
        mp.checked_local_inflation("130,0.0875", inscribed, radius)
    bound = str(err.value).rsplit("use at most ", 1)[1]
    assert mp.checked_local_inflation(f"{bound},0.0875", inscribed, radius)


@pytest.mark.parametrize("args", [["--nav-ctl", "mppi"], ["--planner", "lattice"],
                                  ["--local-inflation", "100"], ["--local-inflation", "-1,0.1"]])
def test_cli_refuses_bad_choices(tmp_path, args):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "out"), *args], capture_output=True, text=True)
    assert run.returncode == 2, run.stdout + run.stderr
    assert not (tmp_path / "out").exists()


def test_cli_writes_the_choices(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path), "--nav-ctl", "a3h1", "--planner", "smac2d",
                          "--local-inflation", "100,0.0875"], capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr
    data = yaml.safe_load((tmp_path / "nav2_params.yaml").read_text(encoding="utf-8"))
    assert A3H1 in data[CTL[0]][CTL[1]]["controller_plugins"]
    assert "nav ctl a3h1" in run.stdout and "planner smac2d" in run.stdout


# ---- start.sh: 한 줄로 고르기 ----
def _start(tmp_path, args=("pode1", "0.12", "0.10", "1.5708"), tb_installed=True, **env_vars):
    """start.sh는 진짜, make_params · ros2는 받은 인자를 적는 대역."""
    kit = tmp_path / "kit"
    kit.mkdir()
    shutil.copy(KIT / "start.sh", kit)
    (kit / "env.sh").write_text("return 0\n")
    made = tmp_path / "make_params.args"
    (kit / "make_params.py").write_text(
        f"import sys\nopen({str(made)!r}, 'w').write('\\n'.join(sys.argv[1:]))\n"
        "print('params ok')\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.args"
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    # NAV_CTL=tb는 pode_turn_band가 깔려 있어야 띄운다: 대역 설치 경로(share/pode_turn_band/package.xml)
    prefix = tmp_path / "prefix"
    if tb_installed:
        (prefix / "share" / "pode_turn_band").mkdir(parents=True)
        (prefix / "share" / "pode_turn_band" / "package.xml").write_text("<package/>\n")
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}", AMENT_PREFIX_PATH=str(prefix))
    for key in ("PEER_ROBOTS", "DOCK_STUB", "FIXED_LINE_CHECK", "NO_MOTION", "PLAN_KEEP",
                "LOC_TRUST", "RL_POLICY", "RL_SCAN_MASK", "RL_SCAN_MASK_FILL", "CLEANER", "MPPI",
                "NAV_CTL", "NAV_PLANNER", "LOCAL_INFLATION", "GLOBAL_INFLATION", "MPPI_A3",
                "KEEP_TIMED"):
        env.pop(key, None)
    env.update(env_vars)
    run = subprocess.run(["bash", str(kit / "start.sh"), *args], capture_output=True, text=True,
                         env=env, timeout=30)
    for _ in range(50):
        if seen.exists() and seen.read_text().strip():
            break
        time.sleep(0.1)
    launch = seen.read_text().splitlines() if seen.exists() else []
    params = made.read_text().split("\n") if made.exists() else None
    return run, params, launch


OLD_ARGV = ["launch", "./real_pode.launch.py", "namespace:=pode1", "initial_x:=0.12",
            "initial_y:=0.10", "initial_yaw:=1.5708", "plan_keep:=true"]
OLD_PARAMS = ["--speed", "0.12", "--out", "params"]


@pytest.mark.parametrize("env", [{}, {"NAV_CTL": ""}, {"NAV_PLANNER": ""}, {"LOCAL_INFLATION": ""},
                                 {"GLOBAL_INFLATION": ""}, {"NAV_CTL": "rpp"}, {"NAV_PLANNER": "navfn"},
                                 {"NAV_CTL": "rpp", "NAV_PLANNER": "navfn", "LOCAL_INFLATION": ""},
                                 {"MPPI_A3": ""}, {"MPPI_A3": "", "NAV_CTL": ""}])
def test_start_defaults_keep_the_old_commands(tmp_path, env):
    run, params, launch = _start(tmp_path, **env)
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS
    assert launch == OLD_ARGV


# a3h1도 처음 쓰는 controller는 A3g(NAV_CTL=a3g와 같다). A3h1은 controller 선택 토픽으로 바꾼다
@pytest.mark.parametrize("value", ["a3g", "a3h1"])
def test_start_nav_ctl_adds_the_blocks_and_drives_nav2_goals_with_a3g(tmp_path, value):
    run, params, launch = _start(tmp_path, NAV_CTL=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--nav-ctl", value]
    assert launch == OLD_ARGV + [f"goal_controller:={A3G}"]
    assert A3G in run.stdout


# tb는 A3g · TB 블록을 다 넣고 Nav2 goal을 TB로 시작한다. A3g로는 controller 선택 토픽으로 되돌린다
def test_start_nav_ctl_tb_drives_nav2_goals_with_the_tb_block(tmp_path):
    run, params, launch = _start(tmp_path, NAV_CTL="tb")
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--nav-ctl", "tb"]
    assert launch == OLD_ARGV + [f"goal_controller:={TB}"]
    assert TB in run.stdout and A3G in run.stdout


def test_start_nav_ctl_tb_needs_the_turn_band_package(tmp_path):
    run, params, launch = _start(tmp_path, tb_installed=False, NAV_CTL="tb")
    assert run.returncode == 1, run.stdout + run.stderr
    assert "pode_turn_band" in run.stdout and "NAV_CTL=a3g" in run.stdout
    time.sleep(0.3)
    assert launch == []


@pytest.mark.parametrize("value", ["a3g", "a3h1", "rpp", ""])
def test_start_other_choices_do_not_need_the_turn_band_package(tmp_path, value):
    run, params, launch = _start(tmp_path, tb_installed=False, NAV_CTL=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert launch[:len(OLD_ARGV)] == OLD_ARGV


# ---- 12-10 도구(run_a3.sh · run_a3g.sh)가 넘기는 MPPI_A3=g는 NAV_CTL=a3g와 같은 뜻 ----
def test_start_mppi_a3_g_is_nav_ctl_a3g(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    run, params, launch = _start(tmp_path / "a", MPPI_A3="g")
    run_b, params_b, launch_b = _start(tmp_path / "b", NAV_CTL="a3g")
    assert run.returncode == 0 and run_b.returncode == 0, run.stdout + run_b.stdout
    assert params == params_b == OLD_PARAMS + ["--nav-ctl", "a3g"]
    assert launch == launch_b == OLD_ARGV + [f"goal_controller:={A3G}"]


@pytest.mark.parametrize("env", [{"MPPI_A3": "f"}, {"MPPI_A3": "e"},
                                 {"MPPI_A3": "1"}, {"MPPI_A3": "h1"}, {"MPPI_A3": " g"},
                                 {"MPPI_A3": "g", "NAV_CTL": "a3g"},
                                 {"MPPI_A3": "g", "NAV_CTL": "rpp"},
                                 {"MPPI_A3": "g", "MPPI": "1"}])
def test_start_refuses_bad_mppi_a3(tmp_path, env):
    run, params, launch = _start(tmp_path, **env)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "MPPI_A3" in run.stdout or "NAV_CTL" in run.stdout
    assert params is None and launch == []


# ---- LOCAL_INFLATION 범위(make_params.py가 봄)도 exit 2, 아무것도 띄우지 않는다 ----
@pytest.mark.parametrize("name, value, word", [
    ("LOCAL_INFLATION", "0,0.1", "local inflation"),
    ("LOCAL_INFLATION", "100,0.07", "local inflation"),
    ("LOCAL_INFLATION", "1000,0.0875", "local inflation"),
    ("GLOBAL_INFLATION", "0,0.25", "global inflation"),
    ("GLOBAL_INFLATION", "3,0.05", "global inflation")])
def test_start_refuses_out_of_range_inflation_with_exit_2(tmp_path, name, value, word):
    kit = tmp_path / "kit"
    kit.mkdir()
    for script in ("start.sh", "make_params.py"):
        shutil.copy(KIT / script, kit)
    (kit / "env.sh").write_text("return 0\n")
    # 사본의 make_params.py는 로봇처럼 ~/nav2fleet_ws/src에서 원본을 찾는다
    home = tmp_path / "home"
    (home / "nav2fleet_ws").mkdir(parents=True)
    (home / "nav2fleet_ws" / "src").symlink_to(ROOT)
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.args"
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}", HOME=str(home))
    for key in ("NAV_CTL", "NAV_PLANNER", "MPPI_A3", "MPPI", "NO_MOTION", "RL_POLICY", "CLEANER",
                "LOCAL_INFLATION", "GLOBAL_INFLATION"):
        env.pop(key, None)
    env[name] = value
    run = subprocess.run(["bash", str(kit / "start.sh"), "pode1", "0.12", "0.10", "1.5708"],
                         capture_output=True, text=True, env=env, timeout=60)
    assert run.returncode == 2, run.stdout + run.stderr
    assert word in run.stderr
    time.sleep(0.3)
    assert not seen.exists() and not (kit / "params").exists()


def test_start_nav_planner_smac2d(tmp_path):
    run, params, launch = _start(tmp_path, NAV_PLANNER="smac2d")
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--planner", "smac2d"]
    assert launch == OLD_ARGV


@pytest.mark.parametrize("value", ["100,0.0875", "3,0.15", "15.5,.2"])
def test_start_local_inflation(tmp_path, value):
    run, params, launch = _start(tmp_path, LOCAL_INFLATION=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--local-inflation", value]
    assert launch == OLD_ARGV


@pytest.mark.parametrize("value", ["3,0.25", "5,.3", "15,0.15"])
def test_start_global_inflation(tmp_path, value):
    run, params, launch = _start(tmp_path, GLOBAL_INFLATION=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--global-inflation", value]
    assert launch == OLD_ARGV


def test_start_both_inflations(tmp_path):
    run, params, _ = _start(tmp_path, LOCAL_INFLATION="100,0.0875", GLOBAL_INFLATION="3,0.25")
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--local-inflation", "100,0.0875",
                                   "--global-inflation", "3,0.25"]


def test_start_all_three(tmp_path):
    run, params, launch = _start(tmp_path, NAV_CTL="a3g", NAV_PLANNER="smac2d",
                                 LOCAL_INFLATION="100,0.0875")
    assert run.returncode == 0, run.stdout + run.stderr
    assert params == OLD_PARAMS + ["--nav-ctl", "a3g", "--planner", "smac2d",
                                   "--local-inflation", "100,0.0875"]
    assert launch == OLD_ARGV + [f"goal_controller:={A3G}"]


@pytest.mark.parametrize("env, word", [
    ({"NAV_CTL": "mppi"}, "bad NAV_CTL"), ({"NAV_CTL": "A3G"}, "bad NAV_CTL"),
    ({"NAV_CTL": "a3h2"}, "bad NAV_CTL"), ({"NAV_CTL": "1"}, "bad NAV_CTL"),
    ({"NAV_CTL": " a3g"}, "bad NAV_CTL"), ({"NAV_CTL": "TB"}, "bad NAV_CTL"),
    ({"NAV_CTL": "tb2"}, "bad NAV_CTL"),
    ({"NAV_PLANNER": "lattice"}, "bad NAV_PLANNER"), ({"NAV_PLANNER": "SMAC2D"}, "bad NAV_PLANNER"),
    ({"LOCAL_INFLATION": "100"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "100,0.1,3"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "a,b"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "-1,0.1"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "100,-0.1"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "100;rm"}, "bad LOCAL_INFLATION"),
    ({"LOCAL_INFLATION": "100, 0.1"}, "bad LOCAL_INFLATION"),
    ({"GLOBAL_INFLATION": "3"}, "bad GLOBAL_INFLATION"),
    ({"GLOBAL_INFLATION": "3,0.25,1"}, "bad GLOBAL_INFLATION"),
    ({"GLOBAL_INFLATION": "a,b"}, "bad GLOBAL_INFLATION"),
    ({"GLOBAL_INFLATION": "-3,0.25"}, "bad GLOBAL_INFLATION"),
    ({"GLOBAL_INFLATION": "3;rm"}, "bad GLOBAL_INFLATION"),
    ({"GLOBAL_INFLATION": "3, 0.25"}, "bad GLOBAL_INFLATION"),
    # 한 번에 시험 controller 하나
    ({"MPPI": "1", "NAV_CTL": "a3g"}, "NAV_CTL"), ({"MPPI": "1", "NAV_CTL": "rpp"}, "NAV_CTL"),
    ({"RL_POLICY": "store_arena_acd3", "NAV_CTL": "a3g"}, "NAV_CTL"),
    ({"CLEANER": "1", "NAV_CTL": "a3h1"}, "NAV_CTL"),
    ({"MPPI": "1", "NAV_CTL": "tb"}, "NAV_CTL"),
    ({"RL_POLICY": "store_arena_acd3", "NAV_CTL": "tb"}, "NAV_CTL"),
    ({"CLEANER": "1", "NAV_CTL": "tb"}, "NAV_CTL"),
    ({"MPPI_A3": "g", "NAV_CTL": "tb"}, "MPPI_A3"),
    ({"CLEANER": "1", "NAV_PLANNER": "smac2d"}, "NAV_PLANNER"),
])
def test_start_refuses_bad_choices(tmp_path, env, word):
    run, params, launch = _start(tmp_path, **env)
    assert run.returncode == 2, run.stdout + run.stderr
    assert word in run.stdout
    assert params is None and launch == []


def test_launch_passes_goal_controller_to_nav2_with_an_empty_default():
    import ast
    import re
    text = (KIT / "real_pode.launch.py").read_text(encoding="utf-8")
    tree = ast.parse(text)
    [nav2_args] = [ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
                   and any(getattr(t, "id", "") == "NAV2_ARGS" for t in n.targets)]
    assert "goal_controller" in nav2_args
    assert re.search(r'DeclareLaunchArgument\("goal_controller", default_value=""', text)
    nav2 = (ROOT / "pode" / "pode_nav_config" / "launch" / "nav2.launch.py").read_text("utf-8")
    assert re.search(r'DeclareLaunchArgument\("goal_controller", default_value=""', nav2)


def test_deploy_sends_the_turn_band_package_and_builds_it_apart():
    import re
    text = (KIT / "deploy.sh").read_text(encoding="utf-8")
    packages = re.search(r"^packages=\(([^)]*)\)", text, re.M).group(1).split()
    assert "pode/pode_turn_band" in packages
    assert (ROOT / "pode" / "pode_turn_band" / "package.xml").is_file()
    # 로봇 빌드: 나머지를 먼저(TB 빼고), TB는 따로. TB가 실패해도 나머지와 NAV_CTL=a3g는 그대로다
    assert "colcon build --packages-skip pode_turn_band" in text
    assert "colcon build --packages-select pode_turn_band" in text
    assert text.index("--packages-skip pode_turn_band") < text.index("--packages-select pode_turn_band")


def test_md5_check_looks_at_the_turn_band_package_when_the_commit_has_it():
    text = (KIT / "transport_cleaner" / "md5_check.sh").read_text(encoding="utf-8")
    assert '"$rev:pode/pode_turn_band"' in text and "pkgs+=(pode/pode_turn_band)" in text


def test_deploy_sends_the_delay_comp_package():
    import re
    text = (KIT / "deploy.sh").read_text(encoding="utf-8")
    packages = re.search(r"^packages=\(([^)]*)\)", text, re.M).group(1).split()
    assert "pode/pode_delay_comp" in packages
    assert (ROOT / "pode" / "pode_delay_comp" / "package.xml").is_file()


@pytest.mark.parametrize("env", [{"NAV_CTL": "a3g"}, {"NAV_CTL": "rpp"}, {"NAV_CTL": "tb"},
                                 {"NAV_PLANNER": "smac2d"},
                                 {"NAV_PLANNER": "navfn"}, {"LOCAL_INFLATION": "100,0.0875"},
                                 {"GLOBAL_INFLATION": "3,0.25"}, {"MPPI_A3": "g"}])
def test_no_motion_refuses_the_nav_choices(tmp_path, env):
    run, params, launch = _start(tmp_path, ("pode1",), NO_MOTION="1", **env)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "NO_MOTION" in run.stdout
    assert params is None and launch == []
