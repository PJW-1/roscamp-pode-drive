"""one_pode.launch.py가 무엇을 띄우기 전에 격리를 검사하는지 본다."""
import importlib.util
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

launch = pytest.importorskip("launch")
pytest.importorskip("rclpy")

LAUNCH = Path(__file__).parents[1] / "launch" / "one_pode.launch.py"
URDF = Path(__file__).parents[1] / "urdf" / "pode_sim.urdf.xacro"
FAST_DDS = ("ROS_STATIC_PEERS", "RMW_IMPLEMENTATION", "ROS_DISCOVERY_SERVER",
            "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
            "FASTDDS_ENVIRONMENT_FILE", "FASTDDS_BUILTIN_TRANSPORTS")


@pytest.fixture
def one(monkeypatch, tmp_path):
    spec = importlib.util.spec_from_file_location("one_pode_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setenv("ROS_DOMAIN_ID", "44")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    for name in FAST_DDS:
        monkeypatch.delenv(name, raising=False)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(module, "get_rmw_implementation_identifier", lambda: "rmw_fastrtps_cpp")
    return module


def run(module, **overrides):
    """ros2 launch처럼 인자 기본값을 넣고(overrides로 바꾸고) OpaqueFunction을 실행한다."""
    context = launch.LaunchContext()
    *args, start = module.generate_launch_description().entities
    for action in args:
        action.visit(context)
    context.launch_configurations.update(overrides)
    return start.execute(context)


def test_the_default_layout_is_the_real_arena_v7(one):
    assert one.ARGS["layout"][0] == "v7"
    assert one.ARGS["start"][0] == ""  # 비면 drive_check 기본 계획의 시작 지점


def spawned_at(one, monkeypatch, **overrides):
    """pode()에 넘긴 (x, y, yaw)."""
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    seen = []
    monkeypatch.setattr(launch_parts, "pode", lambda ns, x, y, yaw, **kw: seen.append((x, y, yaw))
                        or [])
    run(one, **overrides)
    [pose] = seen
    return pose


def test_without_layout_and_start_the_pode_stands_where_drive_check_starts(one, monkeypatch):
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim.stage2_plan import pick_layout_plan, start_node
    layout, plan = pick_layout_plan(None, None)
    site = load_fleet_map(layout)
    x, y, _ = spawned_at(one, monkeypatch)
    assert (x, y) == site.node_pose("O_IN")
    # drive_check의 시작 검사(START_M 0.15 m)를 통과한다
    assert math.dist((x, y), site.node_pose(start_node(plan))) <= 0.15


def test_d2_without_start_stands_on_p1(one, monkeypatch):
    from fleet_core.fleet_map import load_fleet_map
    x, y, _ = spawned_at(one, monkeypatch, layout="d2")
    assert (x, y) == load_fleet_map("d2").node_pose("P-1")


@pytest.mark.parametrize("layout, node", [("v7", "O_IN"), ("d2", "P-1"), ("d", "P-1"),
                                          ("c", "P-1"), ("d2_shelf", "P-1")])
def test_without_start_every_layout_stands_on_its_plan_start_with_its_yaw(
        one, monkeypatch, layout, node):
    import fleet_core
    import yaml
    from fleet_gz_sim.stage2_plan import pick_layout_plan, start_node
    assert start_node(pick_layout_plan(layout, None)[1]) == node
    # 정답은 지도 yaml 원문에서 바로 읽는다(launch가 쓰는 start_poses를 거치지 않게)
    data = Path(fleet_core.__file__).parent / "data" / f"fleet_map_{layout}.yaml"
    raw = yaml.safe_load(data.read_text())["nodes"][node]
    want = (raw["x"], raw["y"], math.radians(raw.get("yaw_deg", 0.0)))
    assert spawned_at(one, monkeypatch, layout=layout) == pytest.approx(want)


def test_an_explicit_start_wins(one, monkeypatch):
    from fleet_core.fleet_map import load_fleet_map
    x, y, _ = spawned_at(one, monkeypatch, start="P-2")
    assert (x, y) == load_fleet_map("v7").node_pose("P-2")
    x, y, _ = spawned_at(one, monkeypatch, layout="d2", start="P-3")
    assert (x, y) == load_fleet_map("d2").node_pose("P-3")


def test_the_fixed_line_check_is_off_unless_asked(one, monkeypatch):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    seen = {}
    monkeypatch.setattr(launch_parts, "pode", lambda *a, **kw: seen.update(kw) or [])
    run(one)
    assert seen["fixed_line_check"] is False


@pytest.mark.parametrize("text, off", [("true", False), ("false", True)])
def test_the_fixed_line_check_switch_reaches_pode(one, monkeypatch, text, off):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    seen = {}
    monkeypatch.setattr(launch_parts, "pode", lambda *a, **kw: seen.update(kw) or [])
    run(one, fixed_line_collision_check=text)
    assert seen["fixed_line_check"] is not off
    with pytest.raises(ValueError, match="fixed_line_collision_check"):
        run(one, fixed_line_collision_check="no")


def test_domain_6_starts_nothing(one, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "6")
    with pytest.raises(RuntimeError, match="ROS_DOMAIN_ID"):
        run(one)


def test_other_rmw_starts_nothing(one, monkeypatch):
    monkeypatch.setattr(one, "get_rmw_implementation_identifier", lambda: "rmw_cyclonedds_cpp")
    with pytest.raises(RuntimeError, match="rmw_cyclonedds_cpp"):
        run(one)


def need(*packages):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    for package in packages:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            pytest.skip(f"{package} is not installed")


def environment(actions) -> dict:
    return {"".join(s.perform(None) for s in a.name): "".join(s.perform(None) for s in a.value)
            for a in actions if type(a).__name__ == "SetEnvironmentVariable"}


def test_isolated_launch_keeps_gazebo_transport_on_this_computer(one, monkeypatch):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    monkeypatch.delenv("GZ_IP", raising=False)
    monkeypatch.delenv("GZ_PARTITION", raising=False)
    actions = run(one)
    env = environment(actions)
    assert env["GZ_IP"] == "127.0.0.1" and env["GZ_PARTITION"] == "fleet_gz_44"
    kinds = [type(a).__name__ for a in actions]
    assert "ExecuteProcess" in kinds and "IncludeLaunchDescription" in kinds


def test_gazebo_ip_from_the_shell_is_not_used(one, monkeypatch):
    """셸에 LAN 주소가 GZ_IP로 남아 있어도 Gazebo는 이 컴퓨터 안에서만 통신한다."""
    need("pinky_description", "pode_nav_config", "pode_fsm")
    monkeypatch.setenv("GZ_IP", "192.168.0.10")
    assert environment(run(one))["GZ_IP"] == "127.0.0.1"


def test_one_bridge_carries_the_clock_and_the_robot(one, monkeypatch):
    """gz.launch.py와 같은 조각을 쓴다. 한 대일 때도 브리지 프로세스는 하나다."""
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    made = []
    monkeypatch.setattr(launch_parts, "Node", lambda *a, **kw: made.append(kw) or kw)
    run(one)
    [bridge] = [kw for kw in made if kw["executable"] == "parameter_bridge"]
    topics = [a.split("@")[0] for a in bridge["arguments"]]
    assert topics.count("/clock") == 1 and "/model/pode1/cmd_vel" in topics


def test_joint_states_cover_every_moving_joint():
    """빠진 관절은 TF가 없어 RViz 로봇 모델이 오류가 된다(캐스터 두 개가 빠졌었다)."""
    xacro = pytest.importorskip("xacro")
    need("pinky_description")
    root = ET.fromstring(xacro.process_file(str(URDF), mappings={"name": "pode1"}).toxml())
    moving = {j.get("name") for j in root.iter("joint") if j.get("type") != "fixed"}
    plugin = next(p for p in root.iter("plugin")
                  if p.get("name") == "gz::sim::systems::JointStatePublisher")
    listed = {e.text for e in plugin.iter("joint_name")}
    assert moving and (not listed or moving <= listed)


# ---- 가운데 통로 갈래: gz.launch.py의 nav_map_variant와 같은 뜻 ----
def nav_arguments(actions) -> dict:
    """nav2.launch.py include의 인자(map_server는 map, AMCL은 map_fine을 읽는다)."""
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    context = launch.LaunchContext()

    def text(subs):
        return perform_substitutions(context, normalize_to_list_of_substitutions(subs))
    found = [{text(k): text(v) for k, v in a.launch_arguments} for a in actions
             if type(a).__name__ == "IncludeLaunchDescription"]
    [nav] = [args for args in found if "map_fine" in args]  # nav2.launch.py만 map_fine을 받는다
    return nav


@pytest.mark.parametrize("variant", ["a", "b", "ab", "a1"])
def test_nav_map_variant_changes_only_the_costmap_map(one, variant):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    nav = nav_arguments(run(one, layout="v7", start="O_IN", nav_map_variant=variant))
    assert nav["map"].endswith(f"maps/arena_v7_{variant}.yaml")
    assert Path(nav["map"]).is_file()
    assert nav["map_fine"].endswith("maps/arena_v7_fine.yaml")
    assert nav["keepout_mask"].endswith("maps/arena_v7_keepout.yaml")


def test_nav_map_variant_is_empty_by_default_and_v7_only(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim.fleet_setup import ScenarioUnfit
    assert one.ARGS["nav_map_variant"][0] == ""
    # 비면 v7은 1 cm 지도(갈래 a1), base는 5 cm 지도
    assert nav_arguments(run(one, layout="v7", start="O_IN"))["map"].endswith(
        "maps/arena_v7_a1.yaml")
    assert nav_arguments(run(one, layout="v7", start="O_IN", nav_map_variant="base"))[
        "map"].endswith("maps/arena_v7.yaml")
    with pytest.raises(ScenarioUnfit, match="only for layout v7"):
        run(one, layout="d2", nav_map_variant="b")
    with pytest.raises(ScenarioUnfit, match="nav_map_variant"):
        run(one, layout="v7", start="O_IN", nav_map_variant="x")


def test_the_corridor_box_schedule_runs_with_one_pode_on_o_in(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    actions = run(one, layout="v7", start="O_IN", obstacles="v7_corridor_box")
    assert [a for a in actions if type(a).__name__ == "Node"
            and a.node_executable == "sim_obstacles"]


# ---- 길 유지(pode_plan_keep): 한 대는 nav2.launch.py가 노드를 띄운다 ----
@pytest.mark.parametrize("text, keep", [(None, True), ("true", True), ("false", False)])
def test_the_plan_keep_switch_reaches_pode(one, monkeypatch, text, keep):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    seen = {}
    monkeypatch.setattr(launch_parts, "pode", lambda *a, **kw: seen.update(kw) or [])
    run(one, **({} if text is None else {"plan_keep": text}))
    assert seen["plan_keep"] is keep
    assert seen.get("plan_keep_node", True) is True
    with pytest.raises(ValueError, match="plan_keep"):
        run(one, plan_keep="no")


def test_one_pode_passes_plan_keep_to_nav2(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    nav = nav_arguments(run(one))
    assert (nav["plan_keep"], nav["plan_keep_node"]) == ("true", "true")
    nav = nav_arguments(run(one, plan_keep="false"))
    assert (nav["plan_keep"], nav["plan_keep_node"]) == ("false", "true")


# ---- 켜는 순서(G12): 새 순서가 기본, 예전 순서와 늦은 길 유지 노드는 시험용 ----
def test_one_pode_passes_the_start_order_switches_to_nav2(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    nav = nav_arguments(run(one))
    assert (nav["bt_after_plan_keep"], nav["plan_keep_delay_s"]) == ("true", "0.0")
    nav = nav_arguments(run(one, bt_after_plan_keep="false", plan_keep_delay_s="20"))
    assert (nav["bt_after_plan_keep"], nav["plan_keep_delay_s"]) == ("false", "20.0")
    with pytest.raises(ValueError, match="bt_after_plan_keep"):
        run(one, bt_after_plan_keep="no")


# ---- 통로 먼저(시뮬 시험): 끄면 아무것도 바뀌지 않는다 ----
def pode_call(one, monkeypatch, **overrides):
    """(pode()에 넘긴 인자, pode() 밖에서 더한 action)."""
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    seen = {}
    monkeypatch.setattr(launch_parts, "pode", lambda *a, **kw: seen.update(kw, args=a) or [])
    actions = run(one, layout="v7", start="O_IN", **overrides)
    others = [(a.node_package, a.node_executable) for a in actions if type(a).__name__ == "Node"
              and a.node_executable != "parameter_bridge"]
    return seen, others


def test_aisle_first_is_off_by_default_and_changes_nothing(one, monkeypatch):
    assert one.ARGS["aisle_first"][0] == "false"
    default, default_nodes = pode_call(one, monkeypatch)
    off, off_nodes = pode_call(one, monkeypatch, aisle_first="false")
    assert default["nav_overrides"] is None
    assert off == default and off_nodes == default_nodes
    assert not [n for n in default_nodes if n[1] == "aisle_first"]


def test_aisle_first_adds_exactly_the_node_and_the_override(one, monkeypatch, tmp_path):
    from fleet_gz_sim import launch_parts
    default, default_nodes = pode_call(one, monkeypatch)
    on, on_nodes = pode_call(one, monkeypatch, aisle_first="true")
    assert on.pop("nav_overrides") == launch_parts.AISLE_FIRST_OVERRIDES
    default.pop("nav_overrides")
    assert on == default
    [extra] = [n for n in on_nodes if n not in default_nodes]
    assert extra == ("fleet_gz_sim", "aisle_first")
    assert len(on_nodes) == len(default_nodes) + 1
    # nav_overrides 파일 위에 덮는다(파일의 다른 값은 그대로)
    mine = tmp_path / "mine.yaml"
    mine.write_text("global_costmap:\n  global_costmap:\n    ros__parameters:\n"
                    "      obstacle_layer: {enabled: true, footprint_clearing_enabled: false}\n"
                    "      update_frequency: 2.0\n")
    on, _ = pode_call(one, monkeypatch, aisle_first="1", nav_overrides=str(mine))
    params = on["nav_overrides"]["global_costmap"]["global_costmap"]["ros__parameters"]
    assert params == {"obstacle_layer": {"enabled": False, "footprint_clearing_enabled": False},
                      "update_frequency": 2.0}


def test_aisle_first_node_runs_in_the_robot_namespace_with_sim_time(one, monkeypatch):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    made = []
    real = launch_parts.Node
    monkeypatch.setattr(launch_parts, "Node", lambda *a, **kw: made.append(kw) or real(*a, **kw))
    run(one, layout="v7", start="O_IN", namespace="pode3", aisle_first="true")
    [node] = [kw for kw in made if kw.get("executable") == "aisle_first"]
    assert node["namespace"] == "pode3" and node["parameters"] == [{"use_sim_time": True}]
    assert node["remappings"] == launch_parts.TF_REMAPS


def test_aisle_first_rejects_a_typo(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    with pytest.raises(ValueError, match="aisle_first"):
        run(one, aisle_first="yes")


# ---- 비전 대역 판단 결과와 pode_fsm 사람 감시(시뮬 판용) ----
def test_vision_args_are_off_by_default_and_change_nothing(one, monkeypatch):
    assert one.ARGS["vision_detections"][0] == "false"
    assert one.ARGS["fsm_person_watch"][0] == "false"
    default, default_nodes = pode_call(one, monkeypatch)
    off, off_nodes = pode_call(one, monkeypatch, vision_detections="false",
                               fsm_person_watch="false")
    assert default["fsm_params"] is None and default["vision_detections"] is False
    assert off == default and off_nodes == default_nodes


def test_vision_detections_reaches_pode_and_rejects_a_typo(one, monkeypatch):
    default, default_nodes = pode_call(one, monkeypatch)
    on, on_nodes = pode_call(one, monkeypatch, vision_detections="true")
    assert on.pop("vision_detections") is True
    default.pop("vision_detections")
    assert on == default and on_nodes == default_nodes
    with pytest.raises(ValueError, match="vision_detections"):
        run(one, vision_detections="yes")


def test_fsm_person_watch_sets_the_two_pode_fsm_parameters(one, monkeypatch):
    default, default_nodes = pode_call(one, monkeypatch)
    on, on_nodes = pode_call(one, monkeypatch, fsm_person_watch="true")
    params = on.pop("fsm_params")
    zones = params.pop("person_detour_zones")
    assert params == {"person_watch": True, "person_vision_topic": "vision/detections",
                      "person_cart_classes": "cart object"}
    assert "EXPRESS:0.5,0.794,1.574,0.98" in zones.split(";")
    assert zones.startswith("HALL:0,0,1.98,0.395,0,0.395,1.78,0.63,")
    default.pop("fsm_params")
    assert on == default and on_nodes == default_nodes
    with pytest.raises(ValueError, match="fsm_person_watch"):
        run(one, fsm_person_watch="yes")


def test_person_resume_switches_reach_pode_fsm_only_when_changed(one, monkeypatch):
    assert one.ARGS["fsm_person_resume_straight"][0] == "false"
    assert one.ARGS["fsm_person_cut_lidar_resume"][0] == "true"
    default, _ = pode_call(one, monkeypatch)
    same, _ = pode_call(one, monkeypatch, fsm_person_resume_straight="false",
                        fsm_person_cut_lidar_resume="true")
    assert default["fsm_params"] is None and same == default
    on, _ = pode_call(one, monkeypatch, fsm_person_watch="true",
                      fsm_person_resume_straight="true", fsm_person_cut_lidar_resume="false")
    assert on["fsm_params"]["person_resume_straight"] is True
    assert on["fsm_params"]["person_cut_lidar_resume"] is False
    assert on["fsm_params"]["person_watch"] is True
    for name in ("fsm_person_resume_straight", "fsm_person_cut_lidar_resume"):
        with pytest.raises(ValueError, match=name):
            run(one, **{name: "yes"})


def test_fsm_params_are_set_only_around_the_pode_fsm_include(monkeypatch):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    sets = []
    real = launch_parts.SetParameter
    monkeypatch.setattr(launch_parts, "SetParameter",
                        lambda *a, **kw: sets.append(a) or real(*a, **kw))
    sources = {}
    real_source = launch_parts.PythonLaunchDescriptionSource

    def source(path):
        sources[Path(path).name] = real_source(path)
        return sources[Path(path).name]

    monkeypatch.setattr(launch_parts, "PythonLaunchDescriptionSource", source)
    actions = launch_parts.pode("pode1", 0.5, 0.6, 1.9, nav_map="m.yaml", nav_map_fine="f.yaml",
                                fsm_params={"person_watch": True})
    assert sets == [("person_watch", True)]
    [group] = [a for a in actions if type(a).__name__ == "GroupAction"]
    inside = [a for a in group.get_sub_entities()
              if type(a).__name__ in ("SetParameter", "IncludeLaunchDescription")]
    assert [type(a).__name__ for a in inside] == ["SetParameter", "IncludeLaunchDescription"]
    assert inside[1].launch_description_source is sources["pode_fsm.launch.py"]
    sets.clear()
    plain = launch_parts.pode("pode1", 0.5, 0.6, 1.9, nav_map="m.yaml", nav_map_fine="f.yaml")
    assert sets == [] and not [a for a in plain if type(a).__name__ == "GroupAction"]


# ---- keepout 마스크 바꿔 끼우기 (시뮬 시험) ----

def test_keepout_mask_file_replaces_only_the_mask(one, monkeypatch, tmp_path):
    assert one.ARGS["keepout_mask_file"][0] == ""
    default, default_nodes = pode_call(one, monkeypatch)
    assert default["keepout_mask"].endswith("arena_v7_keepout.yaml")
    mask = tmp_path / "lock.yaml"
    mask.write_text("image: lock.pgm\n")
    mine, mine_nodes = pode_call(one, monkeypatch, keepout_mask_file=str(mask))
    assert mine.pop("keepout_mask") == str(mask)
    default.pop("keepout_mask")
    assert mine == default and mine_nodes == default_nodes
    # keepout을 끄면 마스크 파일을 줘도 필터를 띄우지 않는다
    off, _ = pode_call(one, monkeypatch, keepout="false", keepout_mask_file=str(mask))
    assert off["keepout_mask"] == ""


def test_keepout_mask_file_must_exist(one, tmp_path):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    with pytest.raises(ValueError, match="keepout_mask_file"):
        run(one, layout="v7", start="O_IN", keepout_mask_file=str(tmp_path / "missing.yaml"))


def test_aisle_first_params_differ_only_in_the_global_obstacle_layer(tmp_path):
    need("pode_nav_config", "pode_avoidance")
    import yaml
    from fleet_gz_sim import launch_parts
    base = launch_parts.share("pode_nav_config") / "params" / "nav2_params.yaml"
    plain = yaml.safe_load(launch_parts.sim_nav_params(
        base, tmp_path / "a.yaml", avoidance=launch_parts.avoidance_file()).read_text())
    aisle = yaml.safe_load(launch_parts.sim_nav_params(
        base, tmp_path / "b.yaml", overrides=launch_parts.with_aisle_first(None),
        avoidance=launch_parts.avoidance_file()).read_text())
    layer = aisle["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]
    assert layer["enabled"] is False
    plain_layer = plain["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]
    assert plain_layer["enabled"] is True
    layer["enabled"] = True
    assert aisle == plain


# ---- 라이다 근거리 필터(시뮬 전용): gz.launch.py와 같은 뜻 ----
def _bridge_and_filters(one, monkeypatch, **overrides):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    from fleet_gz_sim import launch_parts
    made = []
    monkeypatch.setattr(launch_parts, "Node", lambda *a, **kw: made.append(kw) or kw)
    run(one, **overrides)
    [bridge] = [kw for kw in made if kw["executable"] == "parameter_bridge"]
    return bridge, [kw for kw in made if kw["executable"] == "lidar_near_filter"]


def test_the_lidar_near_filter_is_off_by_default_in_one_pode(one, monkeypatch):
    assert one.ARGS["lidar_near_filter"][0] == "false"
    bridge, filters = _bridge_and_filters(one, monkeypatch)
    assert filters == []
    assert ("/model/pode1/scan", "/pode1/scan") in bridge["remappings"]


def test_the_lidar_near_filter_reaches_one_pode(one, monkeypatch):
    bridge, filters = _bridge_and_filters(one, monkeypatch, namespace="pode3",
                                          lidar_near_filter="true")
    [node] = filters
    assert node["namespace"] == "pode3" and node["parameters"] == [{"use_sim_time": True}]
    assert ("/model/pode3/scan", "/pode3/scan_gz") in bridge["remappings"]
    assert ("/model/pode3/scan", "/pode3/scan") not in bridge["remappings"]


def test_one_pode_rejects_a_misspelt_lidar_near_filter(one):
    need("pinky_description", "pode_nav_config", "pode_fsm")
    with pytest.raises(ValueError, match="lidar_near_filter"):
        run(one, lidar_near_filter="ture")


# ---- pode_fsm controller_id(시뮬 비교용, 사람 모형 MPPI 칸) ----
def test_fsm_controller_id_is_empty_by_default_and_changes_nothing(one, monkeypatch):
    assert one.ARGS["fsm_controller_id"][0] == ""
    default, default_nodes = pode_call(one, monkeypatch)
    off, off_nodes = pode_call(one, monkeypatch, fsm_controller_id="  ")
    assert default["fsm_params"] is None
    assert off == default and off_nodes == default_nodes


def test_fsm_controller_id_reaches_pode_fsm_with_and_without_person_watch(one, monkeypatch):
    only, _ = pode_call(one, monkeypatch, fsm_controller_id="FollowPathMPPI_X")
    assert only["fsm_params"] == {"controller_id": "FollowPathMPPI_X"}
    both, _ = pode_call(one, monkeypatch, fsm_controller_id="FollowPathMPPI_X",
                        fsm_person_watch="true")
    assert both["fsm_params"]["controller_id"] == "FollowPathMPPI_X"
    assert both["fsm_params"]["person_watch"] is True
