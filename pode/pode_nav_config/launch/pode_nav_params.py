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


# ---- 막힘 복구(blocked_recovery, 기본 끔): Nav2 goal 트리의 복구에 짧은 후진을 더한다 ----
# 기다림은 끈 트리와 같은 5 s, 후진 거리는 pode_fsm local_backup_m, 속도는 reverse_speed_mps와 같다
BLOCKED_WAIT_S = 5.0
BLOCKED_BACKUP_M = 0.10
BLOCKED_BACKUP_MAX_M = 0.10  # 한 번 상한. 한 goal에 두 번이면 합 0.20 m
BLOCKED_BACKUP_MPS = 0.05
BLOCKED_BACKUP_SLACK_S = 3.0  # 후진 시간 한도 = 거리 / 속도 + 이것(0.10 m면 pode_fsm과 같은 5 s)
# 후진이 한 goal에 많아야 두 번(합 0.20 m)이라는 셈은 바깥 RecoveryNode 6번에 기댄다
BLOCKED_OUTER_RETRIES = 6
# RoundRobin과 NavigateRecovery 사이에 둘 수 있는 노드: 자식을 다시 돌리지 않는 제어 노드
BLOCKED_PASS_THROUGH = ("Sequence", "ReactiveSequence", "Fallback", "ReactiveFallback")
TREE_WAIT = '<Wait wait_duration="5.0"/>'


def behavior_look_s(data: dict) -> float:
    """behavior_server가 후진 전에 발자국 충돌을 미리 보는 시간(simulate_ahead_time, s).
    읽지 못하면 ValueError: Nav2 기본값을 가정하지 않는다."""
    try:
        value = data["behavior_server"]["ros__parameters"]["simulate_ahead_time"]
        return float(value)
    except (KeyError, TypeError, ValueError):
        raise ValueError("cannot read behavior_server simulate_ahead_time from the params file"
                         ) from None


def _check_recovery_shape(text: str) -> None:
    import xml.etree.ElementTree as ET
    root = ET.fromstring(text)
    robins = list(root.iter("RoundRobin"))
    waits = [c for rr in robins for c in rr if c.tag == "Wait"]
    if len(robins) != 1 or len(waits) != 1 or len(list(root.iter("Wait"))) != 1:
        raise ValueError("the tree must have exactly one Wait, directly inside its one recovery"
                         " RoundRobin")
    if list(root.iter("BackUp")):
        raise ValueError("the tree already has a BackUp")
    outer = [n for n in root.iter("RecoveryNode") if n.get("name") == "NavigateRecovery"]
    if len(outer) != 1 or outer[0].get("number_of_retries") != str(BLOCKED_OUTER_RETRIES):
        raise ValueError(f"the outer RecoveryNode NavigateRecovery must have"
                         f" number_of_retries={BLOCKED_OUTER_RETRIES}")
    trees = list(root.iter("BehaviorTree"))
    if len(trees) != 1:
        raise ValueError("the tree file must hold exactly one BehaviorTree")
    if outer[0] not in list(trees[0]):
        raise ValueError("NavigateRecovery must be the BehaviorTree's direct child: nothing may"
                         " repeat it")
    # RoundRobin에서 NavigateRecovery까지 사이에는 한 번씩만 도는 제어 노드만 둔다
    parent = {c: p for p in root.iter() for c in p}
    node = parent.get(robins[0])
    while node is not None and node is not outer[0]:
        if node.tag not in BLOCKED_PASS_THROUGH:
            raise ValueError(f"the recovery RoundRobin may sit only under {BLOCKED_PASS_THROUGH}"
                             f" inside NavigateRecovery, found {node.tag}")
        node = parent.get(node)
    if node is None:
        raise ValueError("the recovery RoundRobin must be inside NavigateRecovery")


def tree_with_blocked_recovery(text: str, look_s: float, wait_s: float = BLOCKED_WAIT_S,
                               backup_m: float = BLOCKED_BACKUP_M) -> str:
    """복구 RoundRobin의 Wait 뒤에 BackUp을 더한다. 실패할 때마다 지도 지우기 → 기다림 → 후진을
    하나씩 하고, 그 뒤 PipelineSequence가 다시 계획한다. 시도 상한은 바깥 RecoveryNode 그대로다.
    look_s: behavior_server simulate_ahead_time. 후진 거리가 속도 × look_s 안이어야 움직이기 전에
    끝까지 발자국 충돌을 본다. nav_goal(NavigateToPose)에만 쓴다. follow_path는 트리를 거치지
    않는다(R14)."""
    _check_recovery_shape(text)
    if text.count(TREE_WAIT) != 1:
        raise ValueError(f"the tree must have exactly one {TREE_WAIT}")
    if backup_m <= 0.0:
        raise ValueError(f"backup_m must be above 0, got {backup_m}")
    if backup_m > BLOCKED_BACKUP_MAX_M + 1e-9:
        raise ValueError(f"backup_m {backup_m} is over {BLOCKED_BACKUP_MAX_M} m: two back-ups"
                         f" per goal must stay within {2 * BLOCKED_BACKUP_MAX_M:g} m")
    if backup_m > BLOCKED_BACKUP_MPS * look_s + 1e-9:
        raise ValueError(f"backup_m {backup_m} is longer than {BLOCKED_BACKUP_MPS} m/s x"
                         f" simulate_ahead_time {look_s} s: the back-up would not be checked"
                         " to its end")
    if wait_s < 0.0:
        raise ValueError(f"wait_s must not be negative, got {wait_s}")
    allowance = backup_m / BLOCKED_BACKUP_MPS + BLOCKED_BACKUP_SLACK_S
    i = text.index(TREE_WAIT)
    indent = text[text.rindex("\n", 0, i) + 1:i]
    return (text[:i] + f'<Wait wait_duration="{float(wait_s)}"/>\n'
            + f'{indent}<BackUp backup_dist="{backup_m:g}" backup_speed="{BLOCKED_BACKUP_MPS:g}"'
            + f' time_allowance="{allowance:g}"/>' + text[i + len(TREE_WAIT):])


def _obstacle_layer(data: dict, costmap: str) -> dict:
    node = data.get(costmap, {}).get(costmap, {})
    return node.get("ros__parameters", {}).get("obstacle_layer", {})
