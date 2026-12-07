# ---- Nav2 파라미터 딕셔너리에 회피·피어 설정을 합치는 도우미 ----
import copy
import math
import re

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


# ---- 사람 앞 정지(people_stop, TT-73): 고른 controller를 PeopleStop으로 감싼다 ----
PEOPLE_STOP = "pode_people_stop::PeopleStop"
PEOPLE_CONTROLLERS = ("FollowPath", "FollowPathThrough", "FollowPathGoal")
PEOPLE_DEFAULT_SPEED = 0.12  # 속도 키가 없는 controller(RPP가 아닌 것)의 감속 구간 시작 속도


def people_controllers(text: str) -> tuple[str, ...]:
    """쉼표로 나눈 controller 이름. 비거나 같은 이름이 두 번이면 거절한다."""
    names = tuple(n.strip() for n in text.split(",") if n.strip())
    if not names or len(set(names)) != len(names):
        raise ValueError(
            f"people_stop_controllers must list distinct controller names, got {text!r}")
    return names


PEOPLE_DIAG_TOPIC = "people_diag"  # 감지 상태 기록(std_msgs/String JSON, 로봇 namespace 안)
# 기다림 상한(wait_cap_s)의 가장 짧은 값. pode_fsm은 선 뒤 block_report_s(1.0 s) + local_wait_s(2.0 s) = 3.0 s에
# BLOCKED로 간다(pode_fsm/params.py:20, :60, yield_moves.py _watch_yield). 그 뒤에 온 FollowPath 실패는 막힘이라
# 복구를 다시 시작하지 않는다(core.py nav_result의 not self._blocked). 상한은 PeopleStop이 기다림을 시작한 때부터,
# pode_fsm의 섬 시계는 속도가 0.02 m/s 밑으로 내려간 때부터 세므로 그 차이와 tick 간격에 2.0 s 여유를 둔다
PEOPLE_WAIT_CAP_MIN_S = 5.0


def people_wait_cap(text) -> float:
    """launch 인자 people_stop_wait_cap_s를 숫자로. 0(끔)이거나 PEOPLE_WAIT_CAP_MIN_S 이상만 받는다."""
    try:
        cap = float(text)
    except (TypeError, ValueError):
        cap = math.nan
    if not (math.isfinite(cap) and (cap == 0 or cap >= PEOPLE_WAIT_CAP_MIN_S)):
        raise ValueError(f"people_stop_wait_cap_s must be 0 (off) or a number >= "
                         f"{PEOPLE_WAIT_CAP_MIN_S}, got {text!r}")
    return cap


def with_people_stop(data: dict, names=PEOPLE_CONTROLLERS, person_near: bool = False,
                     hold: bool = False, diag: bool = False, ahead: bool = False,
                     wait_cap_s: float = 0.0) -> dict:
    """names의 controller마다 plugin을 PeopleStop으로 바꾸고 원래 plugin을 people.inner_controller에 둔다.
    hold: 기다림 고정 띠(hold_band_on_wait)를 켠다. diag: 감지 상태를 people_diag에 낸다.
    ahead: 둘레 검사를 띠 앞쪽 · 경로 가까이로 좁힌다(resume_clear_ahead, hold와 함께 쓴다).
    wait_cap_s: 0보다 크면 한 기다림이 이보다 길 때 FollowPath를 실패로 끝낸다(선 채로). 끄면 값을 넣지 않는다
    (플러그인 기본값 = 끔). 켜면 bt_navigator에 상한 표지 BT 라이브러리(PEOPLE_CAP_BT_LIB)도 더한다.
    품은 controller는 같은 이름으로 원래 값을 그대로 읽는다. 감속 구간 시작 속도는 그 controller의
    desired_linear_vel(없으면 MPPI의 vx_max, 그것도 없으면 0.12)이다. 이미 감싼 controller는 다시 감싸지 않는다.
    FollowPathMPPI(RotationShim -> TimingShim -> MPPI)도 같은 이름 아래 값을 그대로 읽으므로 맨 바깥에서 감싼다."""
    people_wait_cap(wait_cap_s)
    controllers = data["controller_server"]["ros__parameters"]
    missing = [n for n in names if n not in controllers]
    if missing:
        raise ValueError(f"people_stop: no controller {', '.join(missing)}")
    for name in names:
        block = controllers[name]
        if block["plugin"] == PEOPLE_STOP:
            continue
        people = dict(block.get("people") or {})
        people.update(inner_controller=block["plugin"], person_near=bool(person_near),
                      max_speed=float(block.get("desired_linear_vel",
                                                block.get("vx_max", PEOPLE_DEFAULT_SPEED))))
        if hold:
            people["hold_band_on_wait"] = True
        if diag:
            people["diag_topic"] = PEOPLE_DIAG_TOPIC
        if ahead:
            people["resume_clear_ahead"] = True
        if wait_cap_s > 0:
            people["wait_cap_s"] = float(wait_cap_s)
        block["plugin"] = PEOPLE_STOP
        block["people"] = people
    if wait_cap_s > 0:
        # 행동 트리의 상한 표지 노드(tree_with_people_cap)를 bt_navigator가 읽게 한다
        navigator = data.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
        libs = list(navigator.get("plugin_lib_names") or [])
        if PEOPLE_CAP_BT_LIB not in libs:
            libs.append(PEOPLE_CAP_BT_LIB)
        navigator["plugin_lib_names"] = libs
    return data


# 사람 앞 상한 표지: PeopleStop이 상한으로 FollowPath를 실패시키면 cap_topic(people_wait_cap)에 참을 낸다.
# 오류 코드 PATIENCE_EXCEEDED는 controller_server의 failure_tolerance 실패도 같아서 표지 토픽으로 가른다
PEOPLE_CAP_BT_LIB = "pode_people_wait_capped_bt_node"
# 문은 FollowPath 오류 코드가 PATIENCE_EXCEEDED이고 상한 표지가 참일 때만 닫힌다(PeopleWaitCapped)
PEOPLE_CAP_GATE = '<Inverter><PeopleWaitCapped error_code="{follow_path_error_code}"/></Inverter>'
# 바깥 복구는 계획 실패도 맡는다: 이번 실패가 계획 실패(compute_path_error_code가 0이 아님)면 닫지 않는다
PEOPLE_CAP_OUTER_GATE = ('<Inverter><PeopleWaitCapped error_code="{follow_path_error_code}" '
                         'planner_error_code="{compute_path_error_code}"/></Inverter>')
# 안쪽 FollowPath 복구와 바깥 복구(그 Sequence가 실패해 NavigateToPose가 끝난다)
_CAP_ANCHORS = (
    (re.compile(r'<Sequence>(\s*)(<WouldAControllerRecoveryHelp error_code="\{follow_path_error_code\}"/>)'),
     PEOPLE_CAP_GATE),
    (re.compile(r'<Sequence>(\s*)(<Fallback>\s*<WouldAControllerRecoveryHelp '
                r'error_code="\{follow_path_error_code\}"/>)'), PEOPLE_CAP_OUTER_GATE),
)


def tree_with_people_cap(text: str) -> str:
    """행동 트리 글에서 FollowPath 복구 두 곳 앞에 PeopleWaitCapped 문을 넣는다. 표지가 없으면 지금과 같다.
    바깥 복구 문은 이번 실패가 계획 실패면 닫지 않는다(계획 실패는 그대로 복구)."""
    for anchor, gate in _CAP_ANCHORS:
        if len(anchor.findall(text)) != 1:
            raise ValueError("PeopleWaitCapped: the tree must have exactly one "
                             f"{anchor.pattern!r}")
        text = anchor.sub(lambda m: f"<Sequence>{m.group(1)}{gate}{m.group(1)}{m.group(2)}", text)
    return text


def tree_with_goal_controller(text: str, controller: str) -> str:
    """행동 트리 글에서 ControllerSelector의 기본값 FollowPathGoal만 controller로 바꾼다."""
    if text.count(GOAL_SELECTOR) != 1:
        raise ValueError(f"the tree must have exactly one {GOAL_SELECTOR}")
    return text.replace(GOAL_SELECTOR, f'default_controller="{controller}"')


def _obstacle_layer(data: dict, costmap: str) -> dict:
    node = data.get(costmap, {}).get(costmap, {})
    return node.get("ros__parameters", {}).get("obstacle_layer", {})
