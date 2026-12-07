# ---- Nav2 노드들을 띄우는 launch 파일 ----
import sys
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitution import Substitution
from launch.substitutions import (
    AndSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
    OrSubstitution,
    PythonExpression,
)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ComposableNode, ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pode_nav_params import (  # noqa: E402
    MPPI,
    merge,
    people_controllers,
    people_wait_cap,
    tree_with_goal_controller,
    tree_with_people_cap,
    with_avoidance,
    with_follow_wall,
    with_mppi_timed,
    with_peers,
    with_people_stop,
)
from start_order import StartAfterServer  # noqa: E402

# ---- 경로와 노드 그룹 상수 ----
SHARE = Path(get_package_share_directory("pode_nav_config"))
LOCALIZATION = ["map_server", "map_server_fine", "amcl"]
NAVIGATION = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
KEEPOUT = ["keepout_mask_server", "costmap_filter_info_server"]
TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]
AVOIDANCE_PACKAGE = "pode_avoidance"
AVOIDANCE_PARAMS = Path("params") / "avoidance.yaml"
AVOIDANCE_LAUNCH = "/launch/avoidance.launch.py"
BT_DEFAULT = SHARE / "bt" / "navigate_to_pose_w_replanning_and_recovery_goal.xml"
BT_KEEP = SHARE / "bt" / "navigate_to_pose_w_replanning_and_recovery_goal_keep.xml"
FOLLOW_WALL_PARAMS = Path("params") / "cleaner_follow_wall.yaml"  # pode_follow_wall 안


# ---- 파라미터 읽기와 launch 치환 클래스 ----
def _read(path) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


class Flag(Substitution):
    def __init__(self, name, value):
        super().__init__()
        self._name = name
        self._value = normalize_to_list_of_substitutions(value)

    def perform(self, context) -> str:
        text = perform_substitutions(context, self._value).strip().lower()
        if text not in ("true", "false"):
            raise ValueError(f"{self._name} must be true or false, got {text!r}")
        return text


class BtXml(Substitution):
    """bt_xml이 비면 plan_keep에 따라 기본 트리나 길 유지 트리, 주면 그 파일.
    mppi_timed면 그 트리의 사본에서 Nav2 goal의 기본 controller만 FollowPathMPPI로 바꾼다.
    people_stop과 0이 아닌 people_stop_wait_cap_s면 사본에 사람 앞 상한 표지 문(tree_with_people_cap)을 넣는다."""

    def __init__(self, given, keep, mppi, people=None, cap=None):
        super().__init__()
        self._given = normalize_to_list_of_substitutions(given)
        self._keep = keep
        self._mppi = mppi
        self._people = people
        self._cap = None if cap is None else normalize_to_list_of_substitutions(cap)

    def perform(self, context) -> str:
        given = perform_substitutions(context, self._given).strip()
        tree = given or str(BT_KEEP if self._keep.perform(context) == "true" else BT_DEFAULT)
        mppi = self._mppi.perform(context) == "true"
        capped = (self._people is not None and self._people.perform(context) == "true" and
                  people_wait_cap(perform_substitutions(context, self._cap)) > 0)
        if not (mppi or capped):
            return tree
        text = Path(tree).read_text(encoding="utf-8")
        if mppi:
            text = tree_with_goal_controller(text, MPPI)
        if capped:
            text = tree_with_people_cap(text)
        with tempfile.NamedTemporaryFile("w", suffix=".xml", prefix="nav2_tree_",
                                         delete=False, encoding="utf-8") as out:
            out.write(text)
        return out.name


class AvoidanceFile(Substitution):
    def __init__(self, given, package):
        super().__init__()
        self._given = normalize_to_list_of_substitutions(given)
        self._package = normalize_to_list_of_substitutions(package)

    def perform(self, context) -> str:
        given = perform_substitutions(context, self._given).strip()
        if given:
            return given
        package = perform_substitutions(context, self._package).strip()
        return str(Path(get_package_share_directory(package)) / AVOIDANCE_PARAMS)


class WithOverlays(Substitution):
    def __init__(self, source, avoidance, mask, vision, strips, peers, follow_wall, mppi,
                 people=None):
        super().__init__()
        self._source = normalize_to_list_of_substitutions(source)
        self._avoidance = normalize_to_list_of_substitutions(avoidance)
        self._mask = normalize_to_list_of_substitutions(mask)
        self._vision = normalize_to_list_of_substitutions(vision)
        self._strips = normalize_to_list_of_substitutions(strips)
        self._peers = normalize_to_list_of_substitutions(peers)
        self._follow_wall = normalize_to_list_of_substitutions(follow_wall)
        self._mppi = normalize_to_list_of_substitutions(mppi)
        # (켬, controller 이름들, person_near, 고정 띠, 감지 기록). None이면 사람 앞 정지 없음
        self._people = None if people is None else [normalize_to_list_of_substitutions(v)
                                                    for v in people]

    def perform(self, context) -> str:
        data = _read(perform_substitutions(context, self._source))
        avoidance = _read(perform_substitutions(context, self._avoidance))
        vision = perform_substitutions(context, self._vision).lower() == "true"
        with_avoidance(data, avoidance, vision)
        if perform_substitutions(context, self._mask):
            merge(data, _read(SHARE / "params" / "keepout.yaml"))
        if perform_substitutions(context, self._strips).strip():
            merge(data, _read(SHARE / "params" / "scan_filter.yaml"))
        if perform_substitutions(context, self._peers) == "true":
            with_peers(data, avoidance)
        if perform_substitutions(context, self._follow_wall) == "true":
            share = Path(get_package_share_directory("pode_follow_wall"))
            with_follow_wall(data, _read(share / FOLLOW_WALL_PARAMS))
        mppi = perform_substitutions(context, self._mppi) == "true"
        if mppi:
            with_mppi_timed(data)
        if self._people is not None:
            on, names, near, hold, diag, ahead, cap = (perform_substitutions(context, v)
                                                       for v in self._people)
            cap_s = people_wait_cap(cap)  # 사람 앞 정지를 꺼도 틀린 값이면 멈춘다
            if on == "true":
                chosen = people_controllers(names)
                if mppi and MPPI not in chosen:
                    # mppi_timed면 Nav2 goal 다리가 FollowPathMPPI로 간다: 목록에 없어도 감싼다
                    chosen = (*chosen, MPPI)
                with_people_stop(data, chosen, near == "true", hold=hold == "true",
                                 diag=diag == "true", ahead=ahead == "true", wait_cap_s=cap_s)
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="nav2_overlay_",
                                         delete=False, encoding="utf-8") as out:
            yaml.safe_dump(data, out, sort_keys=False, allow_unicode=True)
        return out.name


# ---- launch 인자와 노드 구성을 만드는 함수 ----
def generate_launch_description():
    arg = LaunchConfiguration
    namespace = arg("namespace")
    keepout = IfCondition(NotEqualsSubstitution(arg("keepout_mask"), ""))
    filtered = IfCondition(NotEqualsSubstitution(arg("narrow_strips"), ""))
    peers_on = Flag("peer_obstacles", arg("peer_obstacles"))
    wall_on = Flag("follow_wall", arg("follow_wall"))
    mppi_on = Flag("mppi_timed", arg("mppi_timed"))
    stand_in = Flag("vision_stand_in", arg("vision_stand_in"))
    people = (Flag("people_stop", arg("people_stop")), arg("people_stop_controllers"),
              Flag("person_near", arg("person_near")),
              Flag("people_stop_hold", arg("people_stop_hold")),
              Flag("people_stop_diag", arg("people_stop_diag")),
              Flag("people_stop_ahead", arg("people_stop_ahead")),
              arg("people_stop_wait_cap_s"))
    vision = OrSubstitution(Flag("vision_obstacles", arg("vision_obstacles")), stand_in)
    avoidance_file = AvoidanceFile(arg("avoidance_params_file"), arg("avoidance_package"))
    params = ParameterFile(RewrittenYaml(
        source_file=ReplaceString(source_file=WithOverlays(arg("params_file"), avoidance_file,
                                                           arg("keepout_mask"), vision,
                                                           arg("narrow_strips"), peers_on,
                                                           wall_on, mppi_on, people),
                                  replacements={"<robot_namespace>": ("/", namespace)}),
        root_key=namespace, param_rewrites={}, convert_types=True), allow_substs=True)
    log = ["--ros-args", "--log-level", arg("log_level")]
    keep = Flag("plan_keep", arg("plan_keep"))
    keep_node = AndSubstitution(keep, Flag("plan_keep_node", arg("plan_keep_node")))

    # ---- 라이프사이클 매니저 파라미터와 초기 위치 ----
    def manager_params(nodes, autostart=None):
        return {"autostart": ParameterValue(autostart or arg("autostart"), value_type=bool),
                "node_names": nodes}

    # ---- 켜는 순서: 행동 트리가 쓰는 compute_path_keep 서버가 보인 뒤에 주행 쪽을 켠다 ----
    # bt_navigator가 트리를 읽을 때 서버가 없으면 "Error loading XML"로 bringup이 멈춘다(G12).
    # 그래서 주행 쪽 manager는 autostart 없이 띄우고 StartAfterServer(start_order.py)가
    # 서버를 본 뒤 켠다.
    # bt_after_plan_keep:=false면 예전 순서(manager autostart, 기다리지 않음)
    autostart_on = PythonExpression(["'", arg("autostart"), "'.lower() in ('true', '1')"])
    gate_on = AndSubstitution(AndSubstitution(autostart_on, keep),
                              Flag("bt_after_plan_keep", arg("bt_after_plan_keep")))
    # ---- 시험용: 주행 쪽만 늦게 켜기(위치는 먼저 뜬다) ----
    delay = arg("navigation_delay_s")
    nav_autostart = PythonExpression([autostart_on, " and float('", delay, "') <= 0 and '",
                                      gate_on, "' != 'true'"])

    def absolute(context, name):
        ns = perform_substitutions(context, [namespace]).strip("/")
        return "/" + "/".join(p for p in (ns, name) if p)

    def late_navigation(context):
        # 지연과 이름은 읽을 때 숫자·글자로 고정한다(include 인자는 밖으로 새어 다음 로봇 값이 된다)
        seconds = float(perform_substitutions(context, [delay]))
        if gate_on.perform(context) == "true":  # 서버를 기다린 뒤 켠다. 지연도 거기서 지킨다
            return [StartAfterServer(server=absolute(context, "compute_path_keep"),
                                     manager=absolute(context, "lifecycle_manager_navigation"),
                                     delay_s=max(0.0, seconds),
                                     name=absolute(context, "start_after_plan_keep")
                                     .lstrip("/").replace("/", "."))]
        if seconds <= 0:
            return []
        service = absolute(context, "lifecycle_manager_navigation/manage_nodes")
        return [TimerAction(period=seconds, actions=[ExecuteProcess(output="screen", cmd=[
            "ros2", "service", "call", service,
            "nav2_msgs/srv/ManageLifecycleNodes", "{command: 0}"])])]

    initial_pose = {
        "set_initial_pose": True,
        "initial_pose.x": ParameterValue(arg("initial_x"), value_type=float),
        "initial_pose.y": ParameterValue(arg("initial_y"), value_type=float),
        "initial_pose.yaw": ParameterValue(arg("initial_yaw"), value_type=float),
    }
    # ---- Nav2·keepout 노드와 라이프사이클 매니저 목록 ----
    nav_nodes = [
        ("nav2_map_server", "map_server", "nav2_map_server::MapServer", "map_server",
         [{"yaml_filename": arg("map")}], None),
        ("nav2_map_server", "map_server", "nav2_map_server::MapServer", "map_server_fine",
         [{"yaml_filename": arg("map_fine")}], None),
        ("nav2_amcl", "amcl", "nav2_amcl::AmclNode", "amcl", [initial_pose], None),
        ("nav2_controller", "controller_server", "nav2_controller::ControllerServer",
         "controller_server", [], None),
        ("nav2_planner", "planner_server", "nav2_planner::PlannerServer", "planner_server", [],
         None),
        ("nav2_behaviors", "behavior_server", "behavior_server::BehaviorServer",
         "behavior_server", [], None),
        ("nav2_bt_navigator", "bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator",
         [{"default_nav_to_pose_bt_xml": BtXml(arg("bt_xml"), keep, mppi_on, people[0], people[6])}], None),
    ]
    keepout_nodes = [
        ("nav2_map_server", "map_server", "nav2_map_server::MapServer", "keepout_mask_server",
         [{"yaml_filename": arg("keepout_mask")}], keepout),
        ("nav2_map_server", "costmap_filter_info_server",
         "nav2_map_server::CostmapFilterInfoServer", "costmap_filter_info_server", [], keepout),
    ]
    managers = [("lifecycle_manager_localization", LOCALIZATION, None, None),
                ("lifecycle_manager_navigation", NAVIGATION, None, nav_autostart)]
    keepout_manager = [("lifecycle_manager_keepout", KEEPOUT, keepout, None)]

    # ---- 노드를 프로세스·컴포넌트로 만드는 헬퍼 ----
    def processes(nodes):
        return [Node(package=package, executable=executable, name=name, output="screen",
                     parameters=[params, *extra], remappings=TF_REMAPS, arguments=log,
                     condition=cond)
                for package, executable, _, name, extra, cond in nodes]

    def manager_processes(entries):
        return [Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name=name, output="screen", arguments=log,
                     parameters=[manager_params(nodes, auto)], condition=cond)
                for name, nodes, cond, auto in entries]

    def components(nodes):
        return [ComposableNode(package=package, plugin=plugin, name=name,
                               parameters=[params, *extra], remappings=TF_REMAPS,
                               condition=cond)
                for package, _, plugin, name, extra, cond in nodes]

    def manager_components(entries):
        return [ComposableNode(package="nav2_lifecycle_manager",
                               plugin="nav2_lifecycle_manager::LifecycleManager", name=name,
                               parameters=[manager_params(nodes, auto)], condition=cond)
                for name, nodes, cond, auto in entries]

    # ---- 컴포넌트 컨테이너와 보조 노드 ----
    container = ComposableNodeContainer(
        name="nav2_container", namespace="", package="rclcpp_components",
        executable="component_container_isolated", output="screen", arguments=log,
        parameters=[params], remappings=TF_REMAPS,
        composable_node_descriptions=(components(nav_nodes) + manager_components(managers)
                                      + components(keepout_nodes)
                                      + manager_components(keepout_manager)))
    scan_filter = Node(
        package="pode_scan_filter", executable="scan_filter", name="scan_filter",
        output="screen", arguments=log, remappings=TF_REMAPS, condition=filtered,
        parameters=[{"wall_band_m": ParameterValue(arg("wall_band_m"), value_type=float),
                     "strips": ParameterValue(arg("narrow_strips"), value_type=str)}])
    keep_delay = arg("plan_keep_delay_s")
    plan_keep = Node(
        package="pode_plan_keep", executable="plan_keep", name="plan_keep", output="screen",
        arguments=log, respawn=True,
        condition=IfCondition(AndSubstitution(
            keep_node, PythonExpression(["float('", keep_delay, "') <= 0"]))))

    def late_plan_keep(context):
        # 시험용(경합 재현): 길 유지 노드를 이만큼 늦게 띄운다. 값은 읽을 때 고정한다
        seconds = float(perform_substitutions(context, [keep_delay]))
        if seconds <= 0 or keep_node.perform(context) != "true":
            return []
        ns, sim, level = (perform_substitutions(context, [a]) for a in
                          (namespace, arg("use_sim_time"), arg("log_level")))
        return [TimerAction(period=seconds, actions=[GroupAction([
            PushRosNamespace(ns), SetParameter("use_sim_time", sim),
            Node(package="pode_plan_keep", executable="plan_keep", name="plan_keep",
                 output="screen", arguments=["--ros-args", "--log-level", level],
                 respawn=True)])])]
    avoidance = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare(arg("avoidance_package")),
                                       AVOIDANCE_LAUNCH]),
        launch_arguments={
            "namespace": namespace, "use_sim_time": arg("use_sim_time"),
            "log_level": arg("log_level"), "peer_obstacles": peers_on,
            "peer_node": Flag("peer_node", arg("peer_node")), "peer_robots": arg("peer_robots"),
            "vision_obstacles": vision, "vision_stand_in": stand_in,
        }.items())
    use_composition = arg("use_composition")
    # ---- LaunchDescription 반환 ----
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="pode1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("map", description="costmap 지도 yaml(v7 기본 arena_v7_a, 2.5 cm)"),
        DeclareLaunchArgument("map_fine", default_value=arg("map"),
                              description="AMCL 지도 yaml(R15. 시뮬 arena_v7_fine 1 cm,"
                                          " 실물도 arena_v7_fine). 없으면 map"),
        DeclareLaunchArgument("params_file",
                              default_value=str(SHARE / "params" / "nav2_params.yaml"),
                              description="주행 담당의 Nav2 설정"),
        DeclareLaunchArgument("avoidance_package", default_value=AVOIDANCE_PACKAGE,
                              description="회피 패키지. 그 share의 params/avoidance.yaml을 읽고"
                                          " launch/avoidance.launch.py를 로봇 namespace 안에서"
                                          " 띄운다. 회피 담당의 패키지로 바꿀 수 있다"),
        DeclareLaunchArgument("avoidance_params_file", default_value="",
                              description="회피 담당의 설정(FollowPathGoal 값, 비전 관측원 값,"
                                          " peer 층). 비면 avoidance_package의 것."
                                          " 주행 담당의 키가 들어 있으면 뜨지 않는다"),
        DeclareLaunchArgument("bt_xml", default_value="",
                              description="navigate_to_pose 행동 트리 파일. 비면 plan_keep에 따라"
                                          " bt/의 기본 트리나 길 유지 트리(_keep)"),
        DeclareLaunchArgument("keepout_mask", default_value="",
                              description="급행·도크 구역 keepout 마스크 yaml(map_server 형식)."
                                          " 비면 keepout 필터와 그 서버를 띄우지 않는다"),
        DeclareLaunchArgument("vision_obstacles", default_value="false",
                              description="true면 두 costmap의 장애물 층에"
                                          " /<로봇>/vision_obstacles(PointCloud2)를 더한다"),
        DeclareLaunchArgument("vision_stand_in", default_value="false",
                              description="true면(시뮬레이션 전용, 임시) 회피 패키지가 비전 대역"
                                          " 노드를 띄우고 vision_obstacles도 켠다"),
        DeclareLaunchArgument("narrow_strips", default_value="",
                              description="좁은 띠 사각형 \"x0,y0,x1,y1; ...\"(map 좌표)."
                                          " 주면 스캔 거르개를 띄우고"
                                          " costmap이 거른 스캔을 읽는다"),
        DeclareLaunchArgument("wall_band_m", default_value="0.05",
                              description="스캔 거르개: 벽·진열대에서 이만큼 안의 점을 지운다"),
        DeclareLaunchArgument("peer_obstacles", default_value="false",
                              description="true면(임시, 주행 시험용) 다른 로봇의 몸을 두 costmap에"
                                          " 찍는 peer 층(회피 파일의 peer_layer)을 넣고, 회피"
                                          " 패키지가 그 노드를 띄운다"),
        DeclareLaunchArgument("follow_wall", default_value="false",
                              description="true면(청소 로봇) controller_server에 다섯째 controller"
                                          " FollowWall(pode_follow_wall)을 더한다. 품은 RPP의"
                                          " 속도와 충돌 검사는 FollowPath 값을 쓴다"),
        DeclareLaunchArgument("mppi_timed", default_value="false",
                              description="true면(실물 MPPI 측정) FollowPathMPPI를 L1 값과"
                                          " TimingShim(pode_timing_shim)으로 더하고, Nav2 goal의"
                                          " 기본 controller를 FollowPathMPPI로 바꾼 트리 사본을"
                                          " 쓴다. nav2_mppi_controller와 pode_timing_shim이"
                                          " 깔려 있어야"),
        DeclareLaunchArgument("people_stop", default_value="false",
                              description="true면(TT-73, 운반 로봇) people_stop_controllers의"
                                          " controller를 PeopleStop(pode_people_stop)으로 감싼다:"
                                          " 경로 띠 안의 지도에 없는 라이다 점 앞에서 감속 · 정지하고"
                                          " 기다리는 동안 people_wait(Bool)에 true를 낸다."
                                          " pode_people_stop이 깔려 있어야"),
        DeclareLaunchArgument("people_stop_controllers",
                              default_value="FollowPath,FollowPathThrough,FollowPathGoal",
                              description="people_stop:=true일 때 감쌀 controller(쉼표로)."
                                          " mppi_timed:=true면 FollowPathMPPI도 감싼다"),
        DeclareLaunchArgument("person_near", default_value="false",
                              description="people_stop:=true일 때 true면 비전 팀의"
                                          " person_near(Bool, 임시 이름)도 정지 조건에 더한다"),
        DeclareLaunchArgument("people_stop_hold", default_value="false",
                              description="people_stop:=true일 때 true면 기다림 고정 띠"
                                          "(hold_band_on_wait): 기다림을 시작한 때의 띠로 계속 보고,"
                                          " 그 띠와 로봇 둘레 반경이 비어야 다시 간다(12-05 Gazebo 실패 고침)"),
        DeclareLaunchArgument("people_stop_diag", default_value="false",
                              description="people_stop:=true일 때 true면 감지 상태를"
                                          " people_diag(std_msgs/String, JSON 한 줄)에 낸다"),
        DeclareLaunchArgument("people_stop_ahead", default_value="false",
                              description="people_stop_hold:=true일 때 true면 다시 출발의 둘레 검사가"
                                          " 고정 띠 · 지금 띠의 앞쪽, 경로에서 0.12 m 안의 점만 센다"
                                          "(resume_clear_ahead, 12-06)"),
        DeclareLaunchArgument("people_stop_wait_cap_s", default_value="0",
                              description="people_stop:=true일 때 0보다 크면 한 기다림이 이 초보다 길 때"
                                          " FollowPath를 실패(PatienceExceeded)로 끝낸다. 로봇은 서 있고"
                                          " people_wait는 참 그대로(wait_cap_s, 12-06). 0이면 끔."
                                          " 0이 아니면 5 이상(pode_fsm이 BLOCKED에 닿는 3 s + 여유)"),
        DeclareLaunchArgument("peer_node", default_value="true",
                              description="false면 peer 층만 넣고 그 노드는"
                                          " 띄우지 않는다(다른 프로세스가 토픽을 낸다)"),
        DeclareLaunchArgument("peer_robots", default_value="",
                              description="peer_obstacles:=true일 때 로봇 이름들"
                                          "(pode1,pode2,pode3). 나를 뺀 로봇의 몸을 찍는다"),
        DeclareLaunchArgument("plan_keep", default_value="true",
                              description="true(기본)면 Nav2 goal을 다시 계획할 때"
                                          " 길이가 비슷한 다른 길로 바꾸지 않고 지금 길을 지킨다:"
                                          " 행동 트리가 길 유지 노드(pode_plan_keep)를 거쳐"
                                          " 계획한다. false면 기본 트리로 계획한다"),
        DeclareLaunchArgument("plan_keep_node", default_value="true",
                              description="plan_keep:=true일 때 false면 길 유지 노드를 띄우지"
                                          " 않는다(다른 프로세스가 compute_path_keep을 낸다)"),
        DeclareLaunchArgument("bt_after_plan_keep", default_value="true",
                              description="plan_keep:=true일 때 true(기본)면 controller·planner·"
                                          "behavior·bt_navigator를 compute_path_keep 서버가 보인"
                                          " 뒤에 켠다(bt_navigator가 트리를 읽다 실패하지 않게)."
                                          " false면 예전 순서(기다리지 않고 바로 켬)"),
        DeclareLaunchArgument("plan_keep_delay_s", default_value="0",
                              description="시험용(켜는 순서 경합 재현): 0보다 크면 길 유지 노드를"
                                          " 이만큼(초) 늦게 띄운다"),
        DeclareLaunchArgument("initial_x", default_value="0.0"),
        DeclareLaunchArgument("initial_y", default_value="0.0"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("navigation_delay_s", default_value="0",
                              description="시험용: 0보다 크면 controller·planner·behavior·"
                                          "bt_navigator를 이만큼(초) 늦게 켠다. 위치는 먼저 뜬다"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("use_composition", default_value="false",
                              description="true면 노드들을 컨테이너 한 프로세스로 띄운다"),
        GroupAction([
            PushRosNamespace(namespace),
            SetParameter("use_sim_time", arg("use_sim_time")),
            *processes(nav_nodes), *manager_processes(managers),
            *processes(keepout_nodes), *manager_processes(keepout_manager),
        ], condition=UnlessCondition(use_composition)),
        GroupAction([
            PushRosNamespace(namespace),
            SetParameter("use_sim_time", arg("use_sim_time")),
            container,
        ], condition=IfCondition(use_composition)),
        GroupAction([
            PushRosNamespace(namespace),
            SetParameter("use_sim_time", arg("use_sim_time")),
            scan_filter,
            plan_keep,
            avoidance,
        ]),
        OpaqueFunction(function=late_navigation),
        OpaqueFunction(function=late_plan_keep),
    ])
