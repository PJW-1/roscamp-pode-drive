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


def tree_with_goal_controller(text: str, controller: str) -> str:
    """행동 트리 글에서 ControllerSelector의 기본값 FollowPathGoal만 controller로 바꾼다."""
    if text.count(GOAL_SELECTOR) != 1:
        raise ValueError(f"the tree must have exactly one {GOAL_SELECTOR}")
    return text.replace(GOAL_SELECTOR, f'default_controller="{controller}"')


# ---- 통로 가운데 맞추기(rpp_center): 고정 경로 RPP를 CenterShim으로 감싼다 ----
CENTER_SHIM = "pode_rpp_center::CenterShim"
RPP_PLUGIN = "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
CENTERED = (FOLLOW_PATH, "FollowPathThrough")


def with_rpp_center(data: dict) -> dict:
    """앞으로 가는 고정 경로 controller 둘만 감싼다. RPP 값은 같은 이름에 그대로 두어
    안쪽 RPP가 읽는다. 후진과 Nav2 goal controller는 그대로다."""
    controllers = data["controller_server"]["ros__parameters"]
    for name in CENTERED:
        block = controllers[name]
        if block["plugin"] != RPP_PLUGIN:
            raise ValueError(f"rpp_center:=true needs {name} to be {RPP_PLUGIN},"
                             f" got {block['plugin']}")
        block.update(plugin=CENTER_SHIM, center_inner_controller=RPP_PLUGIN)
    return data


# ---- 통로 먼저(aisle_first): 전역 장애물 층을 끈 채 시작하고 pode_aisle_first 노드가 켜고 끈다 ----
AISLE_FIRST_COSTMAP = "global_costmap"


def with_aisle_first(data: dict) -> dict:
    """전역 costmap의 obstacle_layer만 끈다(enabled: false). 다른 값은 그대로다."""
    layer = _obstacle_layer(data, AISLE_FIRST_COSTMAP)
    if not layer:
        raise ValueError(f"aisle_first:=true needs {AISLE_FIRST_COSTMAP}.obstacle_layer"
                         " in the Nav2 params file")
    layer["enabled"] = False
    return data


def _obstacle_layer(data: dict, costmap: str) -> dict:
    node = data.get(costmap, {}).get(costmap, {})
    return node.get("ros__parameters", {}).get("obstacle_layer", {})


# ---- 다가오면 멈춤(closing_guard): 앞으로 가는 controller를 가장 바깥에서 감싼다 ----
CLOSING_SHIM = "pode_closing_guard::ClosingGuardShim"
CLOSING_CHECKER = "pode_closing_guard::GuardProgressChecker"
CLOSING_MODES = ("stop", "dodge")
CLOSING_OFF = ("", "0", "off")
# 감싸지 않는 것: 후진 전용, 가장자리 FollowWall, RL(자기 막기가 있다)
CLOSING_SKIP_NAME = "Reverse"
CLOSING_SKIP_PLUGINS = ("pode_follow_wall::", "pode_rl_controller::")


def closing_guard_mode(text: str) -> str | None:
    """launch 인자 closing_guard를 읽는다. 끔이면 None, 그 밖의 모르는 값은 멈춘다."""
    value = text.strip().lower()
    if value in CLOSING_OFF:
        return None
    if value not in CLOSING_MODES:
        raise ValueError(f"closing_guard must be one of off, stop, dodge (or empty, 0), got {text!r}")
    return value


def closing_guard_targets(data: dict) -> list[str]:
    """controller_plugins 가운데 감쌀 것(앞으로 가는 것)만. 이미 감싼 것은 빼서 두 번 감싸지 않는다."""
    controllers = data["controller_server"]["ros__parameters"]
    targets = []
    for name in controllers["controller_plugins"]:
        block = controllers[name]
        values = [v for v in block.values() if isinstance(v, str)]
        if (CLOSING_SKIP_NAME in name or block["plugin"] == CLOSING_SHIM
                or any(v.startswith(CLOSING_SKIP_PLUGINS) for v in values)):
            continue
        targets.append(name)
    return targets


def with_closing_guard(data: dict, mode: str | None) -> dict:
    """mode가 stop · dodge이면 앞으로 가는 controller와 진행 검사를 감싼다. 품은 플러그인의 값은
    같은 이름에 그대로 두어 안쪽이 읽는다. None이면 아무것도 바꾸지 않는다.
    다른 감싸기(rpp_center 등) 뒤에 불러 가장 바깥이 되게 한다."""
    if mode is None:
        return data
    if mode not in CLOSING_MODES:
        raise ValueError(f"closing_guard mode must be one of {CLOSING_MODES}, got {mode!r}")
    controllers = data["controller_server"]["ros__parameters"]
    for name in closing_guard_targets(data):
        block = controllers[name]
        block.update(plugin=CLOSING_SHIM, closing_guard_inner_controller=block["plugin"],
                     closing_guard_mode=mode)
    for name in controllers["progress_checker_plugins"]:
        block = controllers[name]
        if block["plugin"] != CLOSING_CHECKER:
            block.update(plugin=CLOSING_CHECKER,
                         closing_guard_inner_progress_checker=block["plugin"])
    return data
