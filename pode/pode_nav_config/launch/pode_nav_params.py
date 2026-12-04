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


# ---- 실물 G 판(MPPI_G=1): L1에 DelayCompShim을 끼운 FollowPathMPPI_G를 더한다 ----
MPPI_G = "FollowPathMPPI_G"
DELAY_COMP = "pode_delay_comp::DelayCompShim"
# 시뮬 후보 G(tools/nav_bench/mppi_tune.py)와 같은 값. 시험이 시뮬 G 블록과 견준다
DELAY_COMP_G = {"delay_comp_enabled": True, "delay_comp_delay_s": 0.055,
                "delay_comp_tau_s": 0.065, "delay_comp_use_stamp_age": True}


def with_mppi_g(data: dict) -> dict:
    """with_mppi_timed의 L1(FollowPathMPPI)에 더해, 같은 블록에서 TimingShim과 MPPI 사이에만
    DelayCompShim을 끼운 FollowPathMPPI_G를 controller 목록 끝에 더한다. 트리는 바꾸지 않는다."""
    with_mppi_timed(data)
    controllers = data["controller_server"]["ros__parameters"]
    block = copy.deepcopy(controllers[MPPI])
    block.update(DELAY_COMP_G, timed_controller=DELAY_COMP, inner_controller=MPPI_PLUGIN)
    controllers[MPPI_G] = block
    if MPPI_G not in controllers["controller_plugins"]:
        controllers["controller_plugins"] = [*controllers["controller_plugins"], MPPI_G]
    return data


# ---- 넘김 정착(MPPI_G=1 MPPI_G_SETTLE=1): G의 DelayCompShim에 정착만 켠다(docs/mppi_settle_design_2026-12-04.md) ----
# 나머지 정착 값(문턱 0.3 · 최대 0.4 s · 감속 2.0 · 빈틈 0.075 s)은 DelayCompShim 기본값 그대로다(시뮬 G_settle과 같다)
DELAY_COMP_SETTLE = {"delay_comp_settle_enabled": True}


def with_mppi_g_settle(data: dict) -> dict:
    """with_mppi_g가 더한 FollowPathMPPI_G에 정착을 켠다. G가 없으면 거절한다."""
    controllers = data["controller_server"]["ros__parameters"]
    if MPPI_G not in controllers.get("controller_plugins", []) or MPPI_G not in controllers:
        raise ValueError("mppi_g_settle needs mppi_g (FollowPathMPPI_G is not there)")
    controllers[MPPI_G].update(DELAY_COMP_SETTLE)
    return data


# ---- 잡음 다시 만들기(MPPI_G=1 MPPI_G_REGEN=1): controller 목록의 MPPI 블록 모두에 regen을 켠다 ----
# 잡음 엔진은 프로세스에 하나라, regen 있는 MPPI와 없는 MPPI를 한 controller_server에 두지 않는다
# (docs/tt74_real_criteria_2026-12-07.md 0절 2번)
MPPI_REGEN = {"regenerate_noises": True}
WRAPPER_KEYS = ("primary_controller", "timed_controller", "inner_controller")


def _wraps_mppi(block) -> bool:
    return isinstance(block, dict) and any(block.get(k) == MPPI_PLUGIN for k in WRAPPER_KEYS)


def with_mppi_g_regen(data: dict) -> dict:
    """with_mppi_g가 더한 controller 목록에서 MPPI를 품은 블록 모두에 regenerate_noises를 켠다.
    G가 없으면 거절한다."""
    controllers = data["controller_server"]["ros__parameters"]
    listed = controllers.get("controller_plugins", [])
    if MPPI_G not in listed or MPPI_G not in controllers:
        raise ValueError("mppi_g_regen needs mppi_g (FollowPathMPPI_G is not there)")
    for name in listed:
        if _wraps_mppi(controllers.get(name)):
            controllers[name].update(MPPI_REGEN)
    return data


def tree_with_goal_controller(text: str, controller: str) -> str:
    """행동 트리 글에서 ControllerSelector의 기본값 FollowPathGoal만 controller로 바꾼다."""
    if text.count(GOAL_SELECTOR) != 1:
        raise ValueError(f"the tree must have exactly one {GOAL_SELECTOR}")
    return text.replace(GOAL_SELECTOR, f'default_controller="{controller}"')


def _obstacle_layer(data: dict, costmap: str) -> dict:
    node = data.get(costmap, {}).get(costmap, {})
    return node.get("ros__parameters", {}).get("obstacle_layer", {})
