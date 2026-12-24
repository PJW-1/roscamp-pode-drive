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


# ---- 관제 에이전트의 곧은 이동(agent_guard): 고정 경로 충돌 검사가 꺼져 있어도 이 controller는 본다 ----
GUARDED = "FollowPathGuarded"
GUARDED_TOP_MPS = 0.12  # 앞보기 시간(1.0 s)을 이 속도로 정했다
GUARDED_KEYS = {
    "use_collision_detection": True,
    "max_allowed_time_to_collision_up_to_carrot": 1.0,
    "rotate_to_heading_min_angle": 0.15,  # 관제는 "제자리에서 돌고 곧게 간다"로 검사한다
    # 1.0 rad/s로 돌면 34도를 돌다 관성으로 7도를 넘어가, 관제의 가는 동안 감시가 진열대 옆에서 세웠다(12-24 두 대 장면 점검 H2)
    "rotate_to_heading_angular_vel": 0.5,
}


def with_agent_guard(data: dict) -> dict:
    """다 만들어진 FollowPath 블록을 본떠 FollowPathGuarded를 controller 목록 끝에 더한다.
    다른 controller는 그대로다. rpp_center의 CenterShim은 안쪽 RPP의 충돌 예외를 그대로 올린다."""
    controllers = data["controller_server"]["ros__parameters"]
    block = {**copy.deepcopy(controllers[FOLLOW_PATH]), **GUARDED_KEYS}
    if RPP_PLUGIN not in (block["plugin"], block.get("center_inner_controller")):
        raise ValueError(f"agent_guard:=true needs {FOLLOW_PATH} to be {RPP_PLUGIN},"
                         f" got {block['plugin']}")
    block["desired_linear_vel"] = min(float(block["desired_linear_vel"]), GUARDED_TOP_MPS)
    controllers[GUARDED] = block
    controllers["controller_plugins"] = [*controllers["controller_plugins"], GUARDED]
    return data


# ---- 에이전트 움직임의 충돌 검사 바꾸기(agent_touch): 이미 겹쳐 보이는 물체에 더 가까워지지 않으면 보낸다(pode_touch_guard) ----
# 진열대에 붙어 선 로봇은 칸 크기 때문에 늘 겹쳐 보여, 보통 검사로는 나란히 물러나지도 못한다. 실물 키트에서는 AGENT_TOUCH=1(기본 끔)
TOUCH_SHIM = "pode_touch_guard::TouchShim"
TOUCH_REVERSE = "FollowPathReverseGuarded"  # 휘는 후진
TOUCH_BACK = "backup_guarded"  # 곧은 후진(behavior_server)


def with_agent_touch(data: dict) -> dict:
    """FollowPathGuarded의 검사를 바꾸고, 에이전트의 후진용 controller와 후진 동작을 하나씩 더한다. 다른 것은 그대로다."""
    controllers = data["controller_server"]["ros__parameters"]
    if GUARDED not in controllers["controller_plugins"]:
        raise ValueError("agent_touch:=true needs agent_guard:=true")
    behaviors = data["behavior_server"]["ros__parameters"]
    ahead = {GUARDED: (controllers[GUARDED], GUARDED_KEYS["max_allowed_time_to_collision_up_to_carrot"]),
             TOUCH_REVERSE: (controllers["FollowPathReverse"], behaviors["simulate_ahead_time"])}
    for name, (block, look_s) in ahead.items():
        controllers[name] = {**copy.deepcopy(block), "plugin": TOUCH_SHIM, "touch_inner_controller": block["plugin"],
                             "touch_look_s": float(look_s), "use_collision_detection": False}
    controllers["controller_plugins"] = [*controllers["controller_plugins"], TOUCH_REVERSE]
    body = data["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    behaviors[TOUCH_BACK] = {"plugin": "pode_touch_guard::TouchBackUp", "footprint": body,
                             "patience_s": float(controllers["failure_tolerance"])}
    behaviors["behavior_plugins"] = [*behaviors["behavior_plugins"], TOUCH_BACK]
    return data


# ---- 관제 에이전트의 RL 탈출(agent_escape): 끼인 자리에서 빠져나오는 정책. 몇 초만 쓰고 원래 주행으로 돌아간다 ----
ESCAPE = "FollowPathRLEscape"
ESCAPE_BLOCK = {
    "plugin": "pode_rl_controller::FollowPathRL",  # 회전 shim으로 감싸지 않는다: 정책이 처음부터 후진 · 회전을 고른다
    "policy": "store_arena_escape_E1",
    "scan_topic": "scan",
    "scan_timeout": 0.5,
    "transform_tolerance": 0.2,
    "intra_op_threads": 1,
    "rotate_gain": 1.5,
    "log_period": 1.0,
    "rear_stop_range": 0.0,
    "rear_half_width_deg": 30.0,
    "ema_alpha_v": 1.0,
    "ema_alpha_w": 1.0,
    "closing_stop_range": 0.26,  # 다가오면 멈춤. 늘 켠다(플러그인 기본은 0 = 꺼짐)
    "closing_half_width_deg": 60.0,
    "closing_lookback_s": 1.0,
    "closing_spread_deg": 4.0,
    "closing_mps": 0.08,
    "closing_hold_s": 0.3,
    "closing_min_rays": 2,
}


def with_agent_escape(data: dict) -> dict:
    """FollowPathRLEscape를 controller 목록 끝에 더한다. 다른 controller는 그대로다."""
    controllers = data["controller_server"]["ros__parameters"]
    controllers[ESCAPE] = copy.deepcopy(ESCAPE_BLOCK)
    controllers["controller_plugins"] = [*controllers["controller_plugins"], ESCAPE]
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
