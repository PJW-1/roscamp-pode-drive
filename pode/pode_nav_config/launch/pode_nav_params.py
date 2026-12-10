# ---- Nav2 파라미터 딕셔너리에 회피·피어 설정을 합치는 도우미 ----
import copy

GOAL_KEY = "follow_path_goal"
VISION_KEY = "vision_obstacles"
PEER_LAYER = "peer_layer"
AVOIDANCE_KEYS = (GOAL_KEY, VISION_KEY, PEER_LAYER)
GOAL_CONTROLLER = "FollowPathGoal"
VISION_SOURCE = "vision"
COSTMAPS = ("local_costmap", "global_costmap")
PEER_LANE = "lane"  # peer_layer 안의 관측원 이름
LANE_COSTMAP = "global_costmap"
INFLATION_LAYER = "inflation_layer"


# ---- 딕셔너리 병합과 회피 키 검사 ----
def merge(base: dict, extra: dict) -> None:
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value


def foreign_keys(avoidance: dict) -> list[str]:
    return sorted(set(avoidance) - set(AVOIDANCE_KEYS))


def avoidance_values_in(user: dict) -> list[str]:
    found = []
    if GOAL_CONTROLLER in user.get("controller_server", {}).get("ros__parameters", {}):
        found.append(f"controller_server.{GOAL_CONTROLLER}")
    for name in COSTMAPS:
        if VISION_SOURCE in _obstacle_layer(user, name):
            found.append(f"{name}.obstacle_layer.{VISION_SOURCE}")
    return found


# ---- 회피와 피어 레이어를 파라미터에 적용 ----
def with_avoidance(data: dict, avoidance: dict, vision: bool = False) -> dict:
    foreign = foreign_keys(avoidance)
    if foreign:
        raise ValueError(
            f"the avoidance params file may hold only {', '.join(AVOIDANCE_KEYS)}. "
            f"These settings are the user's (nav2_params.yaml): {', '.join(foreign)}")
    controllers = data["controller_server"]["ros__parameters"]
    if GOAL_CONTROLLER not in controllers:
        if GOAL_KEY not in avoidance:
            raise ValueError(f"the avoidance params file has no {GOAL_KEY}")
        controllers[GOAL_CONTROLLER] = dict(avoidance[GOAL_KEY])
    if vision and VISION_KEY not in avoidance:
        raise ValueError(f"vision_obstacles:=true needs {VISION_KEY} in the avoidance params file")
    if vision:
        for name in COSTMAPS:
            layer = _obstacle_layer(data, name)
            layer["observation_sources"] = f"{layer['observation_sources']} {VISION_SOURCE}"
            layer[VISION_SOURCE] = dict(avoidance[VISION_KEY])
    return data


def with_peers(data: dict, overlay: dict) -> dict:
    if PEER_LAYER not in overlay:
        raise ValueError(f"peer_obstacles:=true needs {PEER_LAYER} in the avoidance params file")
    for name in COSTMAPS:
        node = data[name][name]["ros__parameters"]
        plugins = list(node["plugins"])
        if PEER_LAYER not in plugins:
            plugins.insert(plugins.index(INFLATION_LAYER), PEER_LAYER)
        node["plugins"] = plugins
        layer = copy.deepcopy(overlay[PEER_LAYER])
        # 선 로봇에서 늘인 띠는 계획(global costmap)만 본다: local costmap에 넣으면 그 앞에서 선다
        lane = layer.pop(PEER_LANE, None)
        if lane is not None and name == LANE_COSTMAP:
            layer[PEER_LANE] = lane
            layer["observation_sources"] = f"{layer['observation_sources']} {PEER_LANE}"
        node[PEER_LAYER] = layer
    return data


# ---- 청소 로봇: FollowWall을 다섯째 controller로(계획 6-1, D4) ----
FOLLOW_WALL = "FollowWall"
FOLLOW_PATH = "FollowPath"
# 품은 RPP가 FollowPath를 따라가는 키(make_params.py와 시뮬 sim_nav_params가 FollowPath에서 바꾸는 값)
FOLLOW_WALL_COPIED = ("desired_linear_vel", "use_collision_detection")


def with_follow_wall(data: dict, overlay: dict) -> dict:
    """overlay(pode_follow_wall params/cleaner_follow_wall.yaml)의 FollowWall을 더한다.
    품은 RPP의 속도와 충돌 검사는 이 data의 FollowPath 값을 쓴다. 다른 controller는 그대로다."""
    controllers = data["controller_server"]["ros__parameters"]
    wall = copy.deepcopy(overlay["controller_server"]["ros__parameters"][FOLLOW_WALL])
    for key in FOLLOW_WALL_COPIED:
        wall["rpp"][key] = controllers[FOLLOW_PATH][key]
    controllers[FOLLOW_WALL] = wall
    if FOLLOW_WALL not in controllers["controller_plugins"]:
        controllers["controller_plugins"] = [*controllers["controller_plugins"], FOLLOW_WALL]
    return data


# ---- 실물 MPPI 측정(MPPI=1): FollowPathMPPI를 L1 값과 시간 재기 shim으로 ----
MPPI = "FollowPathMPPI"
MPPI_PLUGIN = "nav2_mppi_controller::MPPIController"
TIMING_SHIM = "pode_timing_shim::TimingShim"
# 경량화 단계 L1. tools/nav_bench/mppi_levels.py의 LEVELS["L1"]과 같아야 한다
# (시험이 시뮬 L1 블록과 견준다)
MPPI_L1 = {"batch_size": 500, "time_steps": 56, "model_dt": 0.05}
# 요약 줄 주기(s)와 느린 호출 기준(ms, 20 Hz 한 주기)
# 실물 launch 로그 수준이 warn이라 요약 줄도 warn으로 내야 기록에 남는다
TIMING = {"summary_period_s": 10.0, "slow_ms": 50.0, "summary_level": "warn"}
GOAL_SELECTOR = 'default_controller="FollowPathGoal"'


def with_mppi_timed(data: dict) -> dict:
    """FollowPathMPPI(RotationShim + MPPI)를 L1 값으로 바꾸고 RotationShim과 MPPI 사이에
    TimingShim을 끼워 controller 목록 끝에 더한다. vx_max는 이 data의 FollowPath 속도다."""
    controllers = data["controller_server"]["ros__parameters"]
    block = copy.deepcopy(controllers[MPPI])
    if block.get("timed_controller", block["primary_controller"]) != MPPI_PLUGIN:
        raise ValueError(f"{MPPI} must wrap {MPPI_PLUGIN}, got {block['primary_controller']}")
    block.update(MPPI_L1, primary_controller=TIMING_SHIM, timed_controller=MPPI_PLUGIN,
                 vx_max=controllers[FOLLOW_PATH]["desired_linear_vel"], **TIMING)
    controllers[MPPI] = block
    if MPPI not in controllers["controller_plugins"]:
        controllers["controller_plugins"] = [*controllers["controller_plugins"], MPPI]
    return data


# ---- 실물 A3 판(MPPI_A3=1): 시뮬 v2 후보를 params/mppi_a3.yaml 그대로 ----
# 실물 MPPI 판의 controller: f = A3f(기본), e = A3e(예비). 값은 params/mppi_a3.yaml
MPPI_A3_BLOCKS = {"f": "FollowPathMPPI_G_settle_A3_e_f", "e": "FollowPathMPPI_G_settle_A3_e"}


def with_mppi_a3(data: dict, overlay: dict, name: str) -> dict:
    """overlay(params/mppi_a3.yaml)에서 name 블록 하나만 controller 목록 끝에 더한다.
    vx_max만 이 data의 FollowPath 속도로 바꾼다(기본 0.12는 시뮬 값과 같다)."""
    if name not in MPPI_A3_BLOCKS.values():
        raise ValueError(f"mppi_a3 block must be one of {sorted(MPPI_A3_BLOCKS.values())}, got {name!r}")
    controllers = data["controller_server"]["ros__parameters"]
    block = copy.deepcopy(overlay["controller_server"]["ros__parameters"][name])
    block["vx_max"] = controllers[FOLLOW_PATH]["desired_linear_vel"]
    controllers[name] = block
    if name not in controllers["controller_plugins"]:
        controllers["controller_plugins"] = [*controllers["controller_plugins"], name]
    return data


# ---- 전역 계획기 고르기: navfn(기본), Smac State Lattice 또는 Smac 2D(운반 로봇만) ----
PLANNERS = ("navfn", "lattice", "smac2d")
PLANNER_ID = "GridBased"  # 행동 트리와 관제가 부르는 이름은 그대로 둔다
LATTICE_PLUGIN = "nav2_smac_planner::SmacPlannerLattice"
# 막힌 goal 대체점 범위는 NavFn과 같게 둔다
LATTICE_KEEP = ("tolerance", "allow_unknown")
# 제자리 회전 후 직진(NavFn + RotationShim 주행)에 맞춘다. Nav2 기본 5.0은 돌지 않고 크게 돈다
LATTICE_ROTATION_PENALTY = 0.5
# 해석적 확장 끄기(12-09 2차 후보): 끄는 값이 없어 최대 길이를 0으로 둔다(거리 > 0이면 시도 안 함)
LATTICE_NO_ANALYTIC = {"analytic_expansion_max_length": 0.0}


# Smac 2D(12-10 판 전 결정). 8방향은 Jazzy SmacPlanner2D 고정이라 값이 없다. 길 다듬기는 2D에서 늘 켜진다
SMAC2D_PLUGIN = "nav2_smac_planner::SmacPlanner2D"
SMAC2D = {
    # 1 cm 전역 지도를 그대로 쓴다(좁은 틈 때문에 1 cm로 바꿈)
    "downsample_costmap": False,
    "downsampling_factor": 1,
    # 장애물 비용 반영: Nav2 설정 안내 예시 값 2.0(Jazzy 코드 기본은 1.0). 1.0보다 비싼 칸을 더 피해 통로 가운데 쪽을 고른다
    "cost_travel_multiplier": 2.0,
    # 제자리 회전 로봇: 도착 방향은 RPP가 맞춘다(NavFn처럼 방향을 보지 않음)
    "use_final_approach_orientation": False,
    "max_iterations": 1000000,
    "max_on_approach_iterations": 1000,
    "max_planning_time": 2.0,
    "terminal_checking_interval": 5000,
    # 길 다듬기: Nav2 기본값
    "smoother": {"max_iterations": 1000, "w_smooth": 0.3, "w_data": 0.2, "tolerance": 1.0e-10,
                 "do_refinement": True, "refinement_num": 2},
}


def with_planner(data: dict, planner: str, lattice_file: str, cleaner: bool = False,
                 analytic_expansion: bool = True) -> dict:
    """planner가 lattice면 GridBased를 SmacPlannerLattice로(lattice_file = 움직임 조각 json), smac2d면
    SmacPlanner2D로 바꾼다. 운반 로봇만 대상이라 청소 로봇(cleaner)과 함께면 거절한다.
    analytic_expansion=False면 해석적 확장을 끈다(lattice만)."""
    if planner not in PLANNERS:
        raise ValueError(f"global_planner must be one of {PLANNERS}, got {planner!r}")
    if planner == "navfn":
        if not analytic_expansion:
            raise ValueError("lattice_analytic_expansion:=false needs global_planner:=lattice")
        return data
    if cleaner:
        raise ValueError(f"global_planner:={planner} is for transport robots only, not the cleaner "
                         "(follow_wall:=true)")
    server = data["planner_server"]["ros__parameters"]
    if planner == "smac2d":
        if not analytic_expansion:
            raise ValueError("lattice_analytic_expansion:=false needs global_planner:=lattice")
        old = server[PLANNER_ID]
        block = {"plugin": SMAC2D_PLUGIN, **copy.deepcopy(SMAC2D)}
        # 막힌 goal 대체점 범위와 모르는 칸은 NavFn과 같게 둔다
        block.update({k: old[k] for k in LATTICE_KEEP if k in old})
        server[PLANNER_ID] = block
        return data
    if not lattice_file:
        raise ValueError("lattice needs a motion primitive file")
    old = server[PLANNER_ID]
    block = {"plugin": LATTICE_PLUGIN, "lattice_filepath": lattice_file,
             "allow_reverse_expansion": False, "rotation_penalty": LATTICE_ROTATION_PENALTY}
    block.update({k: old[k] for k in LATTICE_KEEP if k in old})
    if not analytic_expansion:
        block.update(LATTICE_NO_ANALYTIC)
    server[PLANNER_ID] = block
    return data


# ---- 전역 costmap 몸 모양: box(기본 사각형) 또는 poly(local과 같은 다각형) ----
FOOTPRINTS = ("box", "poly")


def with_global_footprint(data: dict, shape: str, padding: str = "") -> dict:
    """shape가 poly면 global_costmap 발자국을 local_costmap 다각형으로 바꾼다.
    padding이 비면 파일 값 그대로, 아니면 그 값(m)으로 둔다."""
    if shape not in FOOTPRINTS:
        raise ValueError(f"global_footprint must be one of {FOOTPRINTS}, got {shape!r}")
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    if shape == "poly":
        glob["footprint"] = data["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    if str(padding).strip():
        value = float(padding)
        if not 0.0 <= value <= 0.05:
            raise ValueError(f"global_footprint_padding must be 0 ~ 0.05 m, got {value}")
        glob["footprint_padding"] = value
    return data


def tree_with_goal_controller(text: str, controller: str) -> str:
    """행동 트리 글에서 ControllerSelector의 기본값 FollowPathGoal만 controller로 바꾼다."""
    if text.count(GOAL_SELECTOR) != 1:
        raise ValueError(f"the tree must have exactly one {GOAL_SELECTOR}")
    return text.replace(GOAL_SELECTOR, f'default_controller="{controller}"')


def _obstacle_layer(data: dict, costmap: str) -> dict:
    node = data.get(costmap, {}).get(costmap, {})
    return node.get("ros__parameters", {}).get("obstacle_layer", {})
